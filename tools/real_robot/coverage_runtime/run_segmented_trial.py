#!/usr/bin/env python3
"""Bounded ordered FollowPath trial on an already running, localized Nav2 stack.

Preview is the default. --execute enables physical motion only when the existing
collision monitor routes through the trial motor gate. Short sensor stalls are canceled, stopped, and retried at most twice after
verified recovery. No sensor timestamps or collision settings are changed. The stack is paused at exit; localization remains running.
"""
import argparse
import copy
from datetime import datetime
import json
import math
import signal
from pathlib import Path
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy, ReliabilityPolicy
from action_msgs.msg import GoalStatusArray
from geometry_msgs.msg import Twist
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import ComputePathToPose, FollowPath, Spin
from builtin_interfaces.msg import Duration
from nav2_msgs.msg import CollisionMonitorState
from nav2_msgs.srv import ManageLifecycleNodes, IsPathValid
from nav_msgs.msg import Odometry, OccupancyGrid, Path as RosPath
from rcl_interfaces.srv import GetParameters, SetParametersAtomically
from rclpy.parameter import Parameter
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan, Imu
from tf2_ros import Buffer, TransformListener, TransformException

from motor_gate import GUARDED_VELOCITY_TOPIC, MotorGate
from coverage_segments import split_segments, path_prefix, trial_straight_limit
from coverage_recovery import (FreshnessError, RecoveryWindow, check_localization,
                               remaining_polyline)


def position(pose):
    return [pose.position.x, pose.position.y]


def yaw(q):
    return math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))


class Trial:
    def __init__(self, args):
        self.args = args
        self.straight_limit = trial_straight_limit(
            args.max_length, args.max_seconds, getattr(args, 'extended_run', False))
        self.node = rclpy.create_node('ordered_coverage_trial')
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self.node)
        self.latest, self.records, self.statuses = {}, {}, {}
        self.report = {
            'started_at': datetime.now().astimezone().isoformat(),
            'limits': {'path_length_m': args.max_length, 'seconds': args.max_seconds,
                       'odom_travel_m': args.max_length + .8,
                       'straight_run_m': self.straight_limit, 'follow_action_seconds': 22},
            'execute': args.execute, 'motion_goal_sent': False, 'segments': [],
            'recovery_policy': {'max_attempts': 2, 'timeout_seconds': 10.,
                                'stable_seconds': 1.5}, 'recoveries': []}

        self.handle = None
        self.motion_future = None
        self.checkpoint = None
        self.managed = False
        self.zero = None
        self.motor_gate = None
        self.stop_input = None
        self.last_stop_publish = float('-inf')
        self.motion_started = None
        self.odom_origin = None
        self.odom_last = None
        self.odom_distance = 0.0
        self.stopped_at = None
        self.map_trace = []
        self.trace_errors = 0
        self.trace_timer = self.node.create_timer(.1, self.sample_map_trace)
        self.preview = self.node.create_publisher(RosPath, '/coverage/short_trial_path',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        for topic, msg in [('/scan', LaserScan), ('/mapping/scan', LaserScan),
                           ('/imu', Imu), ('/odom_raw', Odometry), ('/odom', Odometry),
                           ('/cmd_vel', Twist), ('/cmd_vel_nav', Twist),
                           ('/cmd_vel_smoothed', Twist),
                           ('/coverage/collision_state', CollisionMonitorState)]:
            self.node.create_subscription(msg, topic, lambda m, t=topic: self.receive(t, m),
                                          qos_profile_sensor_data)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.node.create_subscription(OccupancyGrid, '/map', lambda m: self.receive('/map', m), latched)
        for action in ['navigate_to_pose', 'navigate_through_poses', 'follow_path',
                       'backup', 'drive_on_heading', 'spin']:
            self.node.create_subscription(GoalStatusArray, '/' + action + '/_action/status',
                lambda m, a=action: self.statuses.update({a: m}), latched)

    def sample_map_trace(self):
        if self.motion_started is None:
            return
        try:
            xy = self.pose()  # Reject stale TF; never refresh an acquisition stamp.
            tr = self.buffer.lookup_transform('map', 'base_footprint', rclpy.time.Time())
            stamp = tr.header.stamp.sec + tr.header.stamp.nanosec / 1e9
            if self.map_trace and stamp == self.map_trace[-1]['tf_stamp']:
                return
            self.map_trace.append({'t': time.monotonic(), 'x': xy[0], 'y': xy[1],
                                   'tf_stamp': stamp})
        except Exception:
            self.trace_errors += 1  # Motion's freshness gate handles the stop.

    def receive(self, topic, msg):
        now = time.monotonic()
        self.latest[topic] = (msg, now)
        record = {'t': now}
        if hasattr(msg, 'header'):
            record['age'] = time.time() - msg.header.stamp.sec - msg.header.stamp.nanosec / 1e9
        if isinstance(msg, Twist):
            record.update(v=msg.linear.x, w=msg.angular.z)
        if isinstance(msg, CollisionMonitorState):
            record['state'] = str(msg)
        if topic in ['/odom', '/odom_raw']:
            record.update(x=msg.pose.pose.position.x, y=msg.pose.pose.position.y,
                          yaw=yaw(msg.pose.pose.orientation),
                          v=msg.twist.twist.linear.x, w=msg.twist.twist.angular.z)
        if topic == '/odom_raw' and self.motion_started is not None:
            p = position(msg.pose.pose)
            if self.odom_last is not None:
                self.odom_distance += math.dist(p, self.odom_last)
            self.odom_last = p
            if self.odom_origin is None:
                self.odom_origin = p
        self.records.setdefault(topic, []).append(record)

    def spin(self, seconds):
        until = time.monotonic() + seconds
        while time.monotonic() < until:
            rclpy.spin_once(self.node, timeout_sec=.02)

    def wait(self, future, seconds):
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=seconds)
        if not future.done():
            raise RuntimeError('ROS operation timed out')
        return future.result()

    def service(self, typ, name, request):
        client = self.node.create_client(typ, name)
        try:
            if not client.wait_for_service(timeout_sec=5):
                raise RuntimeError('Missing service: ' + name)
            return self.wait(client.call_async(request), 20)
        finally:
            self.node.destroy_client(client)

    def state(self, node):
        return self.service(GetState, '/' + node + '/get_state', GetState.Request()).current_state.label

    def manage(self, command):
        request = ManageLifecycleNodes.Request()
        request.command = command
        if not self.service(ManageLifecycleNodes, '/lifecycle_manager_navigation/manage_nodes', request).success:
            raise RuntimeError('Navigation lifecycle transition failed')

    def pose(self):
        try:
            tr = self.buffer.lookup_transform('map', 'base_footprint', rclpy.time.Time())
        except TransformException as exc:
            raise FreshnessError('Localization TF unavailable') from exc
        age = time.time() - tr.header.stamp.sec - tr.header.stamp.nanosec / 1e9
        if not -.05 <= age <= .25:
            raise FreshnessError('Localization TF is stale or invalid')
        return [tr.transform.translation.x, tr.transform.translation.y]

    def heading(self):
        self.pose()  # also check TF freshness
        tr = self.buffer.lookup_transform('map', 'base_footprint', rclpy.time.Time())
        return yaw(tr.transform.rotation)

    def fresh(self):
        for topic in ['/scan', '/mapping/scan', '/imu', '/odom_raw']:
            if topic not in self.latest:
                raise FreshnessError('No sensor data: ' + topic)
            msg, arrived = self.latest[topic]
            age = time.time() - msg.header.stamp.sec - msg.header.stamp.nanosec / 1e9
            if time.monotonic() - arrived > .5 or not -.05 <= age <= .5:
                raise FreshnessError('Stale or invalid sensor time: ' + topic)
        self.pose()

    def alignment(self):
        import numpy as np
        from scipy.ndimage import distance_transform_edt
        grid = self.latest['/map'][0]
        scan = self.latest['/mapping/scan'][0]
        tr = self.buffer.lookup_transform('map', scan.header.frame_id, rclpy.time.Time())
        angle = yaw(tr.transform.rotation)
        occupied = np.array(grid.data).reshape(grid.info.height, grid.info.width) >= 65
        distance = distance_transform_edt(~occupied) * grid.info.resolution
        values = []
        # map_server provides an axis-aligned map in this runtime.
        if abs(yaw(grid.info.origin.orientation)) > 1e-6:
            raise RuntimeError('Rotated map origins are not supported by this check')
        for i, r in enumerate(scan.ranges):
            if not math.isfinite(r) or not scan.range_min < r < min(scan.range_max, 4.):
                continue
            a = angle + scan.angle_min + i * scan.angle_increment
            x = tr.transform.translation.x + r * math.cos(a)
            y = tr.transform.translation.y + r * math.sin(a)
            ix = math.floor((x - grid.info.origin.position.x) / grid.info.resolution)
            iy = math.floor((y - grid.info.origin.position.y) / grid.info.resolution)
            if 0 <= ix < grid.info.width and 0 <= iy < grid.info.height:
                values.append(float(distance[iy, ix]))
        return {'hits': len(values), 'fraction_within_15cm': sum(v <= .15 for v in values) / max(1, len(values))}

    @staticmethod
    def collision_config_request():
        return GetParameters.Request(names=[
            'cmd_vel_out_topic', 'StopPolygon.points', 'StopPolygon.min_points',
            'StopPolygon.action_type', 'StopPolygon.enabled', 'scan.topic', 'source_timeout'])

    @staticmethod
    def verify_collision_config(response):
        values = response.values
        try:
            valid = (len(values) == 7 and values[0].string_value == GUARDED_VELOCITY_TOPIC
                and json.loads(values[1].string_value) ==
                    [[.20, .16], [.20, -.16], [-.16, -.16], [-.16, .16]]
                and values[2].integer_value == 3 and values[3].string_value == 'stop'
                and values[4].bool_value and values[5].string_value == '/mapping/scan'
                and 0 < values[6].double_value <= .5)
        except (ValueError, TypeError):
            valid = False
        if not valid:
            raise RuntimeError('Collision configuration differs from the verified recovery gates')

    def configure_goal_tolerance(self):
        value = .08
        request = SetParametersAtomically.Request()
        request.parameters = [
            Parameter('general_goal_checker.xy_goal_tolerance', value=value).to_parameter_msg(),
            Parameter('general_goal_checker.stateful', value=False).to_parameter_msg(),
            Parameter('progress_checker.required_movement_radius', value=.10).to_parameter_msg(),
        ]
        response = self.service(SetParametersAtomically, '/controller_server/set_parameters_atomically', request)
        if not response.result.successful:
            raise RuntimeError('Goal tolerance update rejected: ' + response.result.reason)
        request = GetParameters.Request(names=['general_goal_checker.xy_goal_tolerance',
                                               'general_goal_checker.stateful',
                                               'progress_checker.required_movement_radius'])
        response = self.service(GetParameters, '/controller_server/get_parameters', request)
        if (len(response.values) != 3 or abs(response.values[0].double_value - value) > 1e-6
                or response.values[1].bool_value
                or abs(response.values[2].double_value - .10) > 1e-6):
            raise RuntimeError('Goal tolerance update was not retained')
        self.report['xy_goal_tolerance_m'] = value
        self.report['goal_checker_stateful'] = False
        self.report['progress_radius_m'] = .10
        request = GetParameters.Request(names=['FollowPath.plugin', 'FollowPath.use_collision_detection',
                                               'FollowPath.desired_linear_vel',
                                               'FollowPath.min_approach_linear_velocity'])
        response = self.service(GetParameters, '/controller_server/get_parameters', request)
        if (len(response.values) != 4
                or response.values[0].string_value !=
                'nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController'
                or not response.values[1].bool_value
                or not 0 < response.values[2].double_value <= .15
                or not 0 < response.values[3].double_value <= .05):
            raise RuntimeError('Expected bounded pure pursuit controller with collision checking')
        self.report['controller'] = response.values[0].string_value
        response = self.service(GetParameters, '/collision_monitor/get_parameters',
                                self.collision_config_request())
        self.verify_collision_config(response)

    def run(self):
        self.spin(4)
        self.fresh()
        for action, statuses in self.statuses.items():
            if any(s.status in (1, 2, 3) for s in statuses.status_list):
                raise RuntimeError('Another action is still running: ' + action)
        if '/map' not in self.latest:
            raise RuntimeError('No saved map received')
        self.report['alignment'] = self.alignment()
        a = self.report['alignment']
        if a['hits'] < 30 or a['fraction_within_15cm'] < .60:
            raise RuntimeError('Laser and saved map alignment is insufficient')
        if self.state('controller_server') != 'inactive':
            raise RuntimeError('Pause navigation before starting this trial')
        if self.args.execute:
            response = self.service(GetParameters, '/collision_monitor/get_parameters',
                self.collision_config_request())
            self.verify_collision_config(response)
            if self.node.get_publishers_info_by_topic('/cmd_vel'):
                raise RuntimeError('Unexpected motor command publishers')
            self.configure_goal_tolerance()
            self.zero = self.node.create_publisher(Twist, '/cmd_vel', 10)
            self.motor_gate = MotorGate(self.zero.publish)
            self.node.create_subscription(Twist, GUARDED_VELOCITY_TOPIC, self.motor_gate.receive, 1)
            self.stop_input = self.node.create_publisher(Twist, '/cmd_vel_nav', 10)
        self.managed = True
        self.manage(2)
        if self.args.execute:
            self.verify_velocity_ownership()
        planner = ActionClient(self.node, ComputePathToPose, '/compute_path_to_pose')
        if not planner.wait_for_server(timeout_sec=5):
            raise RuntimeError('Planner unavailable')
        goal = ComputePathToPose.Goal()
        goal.goal.header.frame_id = 'map'
        goal.goal.header.stamp = self.node.get_clock().now().to_msg()
        goal.goal.pose.position.x, goal.goal.pose.position.y = self.args.goal_x, self.args.goal_y
        goal.goal.pose.orientation.w = 1.
        goal.planner_id, goal.use_start = 'GridBased', False
        planned = self.wait(planner.send_goal_async(goal), 10)
        if not planned.accepted:
            raise RuntimeError('Planner rejected request')
        result_future = planned.get_result_async()
        try:
            result = self.wait(result_future, 20)
        except Exception:
            self.wait(planned.cancel_goal_async(), 3)
            raise
        if result.status != 4 or len(result.result.path.poses) < 2:
            raise RuntimeError('Planning failed: ' + str(result.result))
        path = result.result.path
        points = [position(p.pose) for p in path.poses]
        full_length = sum(math.dist(a, b) for a, b in zip(points, points[1:]))
        full_count = len(points)
        path.poses = path.poses[:path_prefix(points, self.args.max_length)]
        points = [position(p.pose) for p in path.poses]
        # Extend total travel independently of each FollowPath action. Keep
        # straight requests within 2 m and 22 s; split corners and reversals.
        segments = split_segments(points, max_length=self.straight_limit)
        if not segments:
            raise RuntimeError('No usable path prefix')
        if any(math.dist(a, b) > .12 for a, b in zip(points, points[1:])):
            raise RuntimeError('Planner path is too sparse for this bounded trial')
        self.report['plan'] = {'points': points, 'length_m': sum(s.length for s in segments),
                               'ranges': [vars(s) for s in segments],
                               'straight_run_limit_m': self.straight_limit,
                               'full_planner_length_m': full_length,
                               'full_planner_points': full_count,
                               'prefix_contains_full_plan': len(points) == full_count}
        if getattr(self.args, 'require_full_plan', False) and len(points) != full_count:
            raise RuntimeError('Full-plan test would truncate the route; preview with a larger bounded budget')
        self.preview.publish(path)
        print('PLAN ' + json.dumps(self.report['plan']), flush=True)
        if not self.args.execute:
            return
        follower = ActionClient(self.node, FollowPath, '/follow_path')
        if not follower.wait_for_server(timeout_sec=5):
            raise RuntimeError('Controller unavailable')
        self.turner = ActionClient(self.node, Spin, '/spin')
        if not self.turner.wait_for_server(timeout_sec=5):
            raise RuntimeError('Collision-checked spin behavior unavailable')
        self.fresh()
        if math.dist(self.pose(), points[0]) > .12:
            raise RuntimeError('Robot moved since planning; request a new path')
        self.motion_started = time.monotonic()
        self.remember_pose()
        self.sample_map_trace()
        for index, segment in enumerate(segments):
            subpath = copy.deepcopy(path)
            subpath.poses = subpath.poses[segment.start:segment.end + 1]
            # These are static map coordinates, never restamped sensor samples.
            subpath.header.stamp.sec = subpath.header.stamp.nanosec = 0
            for i, p in enumerate(subpath.poses):
                p.header.frame_id = subpath.header.frame_id
                p.header.stamp.sec = p.header.stamp.nanosec = 0
                a, b = (subpath.poses[-2], p) if i == len(subpath.poses) - 1 else (p, subpath.poses[i + 1])
                theta = math.atan2(b.pose.position.y - a.pose.position.y, b.pose.position.x - a.pose.position.x)
                p.pose.orientation.x = p.pose.orientation.y = 0.
                p.pose.orientation.z, p.pose.orientation.w = math.sin(theta / 2), math.cos(theta / 2)
            record = {'index': index, 'start': segment.start, 'end': segment.end,
                      'planned_length_m': segment.length,
                      'target': position(subpath.poses[-1].pose), 'attempts': []}
            self.report['segments'].append(record)
            self.run_segment(follower, subpath, record)
        self.report['ordered_prefix_completed'] = True

    def snapshot(self):
        raw = self.latest['/odom_raw'][0].pose.pose
        return {'xy': self.pose(), 'heading': self.heading(),
                'raw_xy': position(raw), 'raw_heading': yaw(raw.orientation)}

    def remember_pose(self):
        self.checkpoint = self.snapshot()

    def verify_velocity_ownership(self):
        motor = self.node.get_publishers_info_by_topic('/cmd_vel')
        guarded = self.node.get_publishers_info_by_topic(GUARDED_VELOCITY_TOPIC)
        if ([p.node_name for p in motor] != [self.node.get_name()] or
                [p.node_name for p in guarded] != ['collision_monitor']):
            raise RuntimeError('Motor command ownership changed or the collision monitor bypasses the gate')

    def close_motor_gate(self):
        if self.motor_gate is not None:
            self.motor_gate.close()

    def publish_stop(self):
        # spin_once can return immediately for our own subscribed zero command.
        # Bound both publishers to 20 Hz even when the callback queue is busy.
        now = time.monotonic()
        if now - getattr(self, 'last_stop_publish', float('-inf')) < .05:
            return
        self.last_stop_publish = now
        if self.zero:
            self.zero.publish(Twist())
        if self.stop_input:
            # Feed zeros through the normal chain too: a canceled controller may
            # stop publishing, but the smoother and monitor must keep evaluating
            # fresh scans throughout the stationary recovery window.
            self.stop_input.publish(Twist())

    def recovery_tick(self, window):
        self.check_budget()
        window.check_deadline(time.monotonic())
        self.publish_stop()
        rclpy.spin_once(self.node, timeout_sec=.02)

    def recovery_wait(self, future, window, seconds=3.):
        deadline = time.monotonic() + seconds
        while not future.done():
            self.recovery_tick(window)
            if time.monotonic() >= deadline:
                raise RuntimeError('Recovery ROS operation timed out; no retry allowed')
        self.check_budget()
        window.check_deadline(time.monotonic())
        return future.result()

    def recovery_service(self, typ, name, request, window):
        client = self.node.create_client(typ, name)
        try:
            if not client.service_is_ready():
                raise RuntimeError('Recovery service unavailable: ' + name)
            return self.recovery_wait(client.call_async(request), window)
        finally:
            self.node.destroy_client(client)

    def cancel_for_recovery(self, window):
        if self.handle is None:
            return
        if not self.handle.accepted or self.motion_future is None:
            raise RuntimeError('Motion goal state is uncertain; no retry allowed')
        if not self.motion_future.done():
            response = self.recovery_wait(self.handle.cancel_goal_async(), window)
            matching = any(bytes(g.goal_id.uuid) == bytes(self.handle.goal_id.uuid)
                           for g in response.goals_canceling)
            # A result can race with the cancel response. It must still be terminal.
            if not self.motion_future.done() and (response.return_code != 0 or not matching):
                raise RuntimeError('Motion cancellation was not acknowledged; no retry allowed')
        reply = self.recovery_wait(self.motion_future, window)
        if reply.status not in (4, 5):  # succeeded / canceled; never resume an aborted goal
            raise RuntimeError('Motion action failed; no sensor recovery retry allowed')
        self.handle = self.motion_future = None

    def recovery_observation(self):
        self.fresh()
        msg = self.latest['/odom_raw'][0]
        speed = msg.twist.twist
        if abs(speed.linear.x) > .02 or abs(speed.angular.z) > .05:
            return None
        smoothed = self.latest.get('/cmd_vel_smoothed')
        if (not smoothed or time.monotonic() - smoothed[1] > .3 or
                abs(smoothed[0].linear.x) + abs(smoothed[0].angular.z) > .005):
            return None
        return [self.latest[t][0].header.stamp.sec + self.latest[t][0].header.stamp.nanosec / 1e9
                for t in ['/scan', '/mapping/scan', '/imu', '/odom_raw']]

    def recovery_obstacle_check(self, path, window):
        # Use current geometry and the active Nav2 costmap, in addition to the
        # unchanged controller collision checking and Collision Monitor.
        scan = self.latest['/mapping/scan'][0]
        tr = self.buffer.lookup_transform('base_footprint', scan.header.frame_id, rclpy.time.Time())
        theta = yaw(tr.transform.rotation)
        hits = 0
        for i, distance in enumerate(scan.ranges):
            if not math.isfinite(distance) or not scan.range_min < distance < scan.range_max:
                continue
            angle = theta + scan.angle_min + i * scan.angle_increment
            x = tr.transform.translation.x + distance * math.cos(angle)
            y = tr.transform.translation.y + distance * math.sin(angle)
            if -.16 <= x <= .20 and -.16 <= y <= .16:
                hits += 1
        if hits >= 3:
            raise RuntimeError('Obstacle remains inside the collision stop polygon')
        state = self.latest.get('/coverage/collision_state')
        if state and state[0].action_type == CollisionMonitorState.STOP:
            raise RuntimeError('Collision monitor still requests a stop')
        response = self.recovery_service(IsPathValid, '/is_path_valid',
            IsPathValid.Request(path=path), window)
        if not response.is_valid:
            raise RuntimeError('Remaining path is blocked in the current costmap')
        return {'stop_polygon_hits': hits, 'remaining_path_valid': True}

    def recover(self, exc, record, original):
        event = {'segment_index': record['index'], 'reason': str(exc),
                 'started': time.monotonic(), 'outcome': 'stopped'}
        self.close_motor_gate()
        self.publish_stop()
        if len(self.report['recoveries']) >= 2:
            raise RuntimeError('Sensor recovery retry limit reached') from exc
        self.report['recoveries'].append(event)
        print('RECOVERY_STOP ' + json.dumps(event), flush=True)
        window = RecoveryWindow(event['started'])
        # Keep zeros flowing while ROS services complete. The old action must
        # reach a terminal state before any future command can be submitted.
        stop_timer = self.node.create_timer(.05, self.publish_stop)
        try:
            self.cancel_for_recovery(window)
            while True:
                self.recovery_tick(window)
                try:
                    stamps = self.recovery_observation()
                except FreshnessError:
                    stamps = None
                if window.observe(time.monotonic(), stamps):
                    break
            if self.checkpoint is None:
                raise RuntimeError('No verified pose checkpoint; cannot recover automatically')
            after = self.snapshot()
            event.update(check_localization(self.checkpoint, after))
            alignment = self.alignment()
            if alignment['hits'] < 30 or alignment['fraction_within_15cm'] < .60:
                raise RuntimeError('Laser/map alignment failed after communication recovery')
            event['alignment'] = alignment
            # Keep the remaining part of this segment only; completed segments
            # are never replanned or replayed after a communication interruption.
            points = [position(p.pose) for p in original.poses]
            last = remaining_polyline(points, self.checkpoint['xy'])
            advance = math.dist(after['raw_xy'], self.checkpoint['raw_xy'])
            progress = remaining_polyline(points, after['xy'],
                minimum=max(0., last['progress_m'] - .08, record.get('resume_progress_m', 0.)),
                maximum=last['progress_m'] + advance + .12)
            continuation = copy.deepcopy(original)
            continuation.poses = continuation.poses[progress['next_index'] - 1:]
            continuation.poses[0].pose.position.x, continuation.poses[0].pose.position.y = progress['points'][0]
            for name in ['controller_server', 'collision_monitor']:
                state = self.recovery_service(GetState, '/' + name + '/get_state', GetState.Request(), window)
                if state.current_state.label != 'active':
                    raise RuntimeError('Required navigation node is no longer active: ' + name)
            config = self.recovery_service(GetParameters, '/collision_monitor/get_parameters',
                self.collision_config_request(), window)
            self.verify_collision_config(config)
            event.update(self.recovery_obstacle_check(continuation, window))
            for name, statuses in self.statuses.items():
                if any(s.status in (1, 2, 3) for s in statuses.status_list):
                    raise RuntimeError('Action still active after recovery cancellation: ' + name)
            self.verify_velocity_ownership()
            # Do not release the stop on an observation that aged during checks.
            if self.recovery_observation() is None:
                raise RuntimeError('Robot/velocity smoother has not stopped after recovery')
            self.check_budget()
            window.check_deadline(time.monotonic())
            record['resume_progress_m'] = progress['progress_m']
            event.update(outcome='ready_to_resume', seconds=time.monotonic() - event['started'],
                         progress_m=progress['progress_m'], remaining_length_m=progress['remaining_length_m'])
            self.remember_pose()
            print('RECOVERY_READY ' + json.dumps(event), flush=True)
            return continuation
        except BaseException as failure:
            event.update(outcome='failed_stopped', error=str(failure),
                         seconds=time.monotonic() - event['started'])
            raise
        finally:
            self.node.destroy_timer(stop_timer)

    def run_segment(self, follower, original, record):
        subpath = original
        while True:
            try:
                self.check_budget()
                self.fresh()
                before = self.pose()
                record.setdefault('pose_before', before)
                self.remember_pose()
                if all(math.dist(before, position(p.pose)) <= .08 for p in subpath.poses):
                    record.update(outcome='already_within_8cm', endpoint_error_m=math.dist(before, record['target']))
                    return
                self.align_heading(yaw(subpath.poses[0].pose.orientation), record)
                self.fresh()
                self.check_budget()
                self.remember_pose()
                goal = FollowPath.Goal(path=subpath, controller_id='FollowPath',
                    goal_checker_id='general_goal_checker', progress_checker_id='progress_checker')
                self.handle = self.wait(follower.send_goal_async(goal), 5)
                if not self.handle.accepted:
                    raise RuntimeError('Controller rejected segment')
                self.report['motion_goal_sent'] = True
                self.motion_future = self.handle.get_result_async()
                started = time.monotonic()
                attempt = {'started': started}
                record['attempts'].append(attempt)
                self.wait_motion(self.motion_future, 22)
                reply = self.motion_future.result()
                attempt.update(seconds=time.monotonic() - started,
                               action_status=reply.status, action_result=str(reply.result))
                self.handle = self.motion_future = None
                if reply.status != 4:
                    raise RuntimeError('Segment controller failed: ' + str(reply.result))
                self.spin(.7)
                self.fresh()
                self.check_budget()
                after = self.pose()
                error = math.dist(after, record['target'])
                record.update(pose_after=after, endpoint_error_m=error, **attempt)
                if error > .10:
                    raise RuntimeError('Controller success did not satisfy endpoint verification')
                record['outcome'] = 'reached_in_order'
                print('SEGMENT ' + json.dumps(record), flush=True)
                return
            except FreshnessError as exc:
                if record['attempts'] and 'action_status' not in record['attempts'][-1]:
                    record['attempts'][-1].update(interrupted_by=str(exc),
                        seconds=time.monotonic() - record['attempts'][-1]['started'])
                subpath = self.recover(exc, record, original)

    def wait_motion(self, future, limit):
        # The goal is already accepted. Keep the exit closed if it finished before the wait.
        if self.motor_gate is None:
            raise RuntimeError('Cannot run motion without the motor gate')
        self.verify_velocity_ownership()
        if future.done():
            return
        self.fresh()
        self.motor_gate.open()
        try:
            self.monitor_motion(future, limit)
        finally:
            self.close_motor_gate()

    def monitor_motion(self, future, limit):
        started = time.monotonic()
        self.stopped_at = None
        while not future.done():
            rclpy.spin_once(self.node, timeout_sec=.02)
            self.fresh()
            self.check_budget()
            self.remember_pose()
            if time.monotonic() - started > limit:
                raise RuntimeError('Motion action exceeded its time limit')
            if '/cmd_vel_nav' in self.latest:
                cmd, received = self.latest['/cmd_vel_nav']
                if time.monotonic() - received < .3 and abs(cmd.linear.x) + abs(cmd.angular.z) > .03:
                    motor = self.latest.get('/cmd_vel')
                    if motor and time.monotonic() - motor[1] < .3 and abs(motor[0].linear.x) + abs(motor[0].angular.z) < .005:
                        self.stopped_at = self.stopped_at or time.monotonic()
                        if time.monotonic() - self.stopped_at > 2.:
                            raise RuntimeError('Motor output stopped by safety chain for over 2 seconds')
                    else:
                        self.stopped_at = None
                else:
                    self.stopped_at = None

    def align_heading(self, target, record):
        delta = math.atan2(math.sin(target - self.heading()), math.cos(target - self.heading()))
        record['heading_error_before_rad'] = delta
        if abs(delta) <= .35:
            return
        self.check_budget()
        self.fresh()
        goal = Spin.Goal(target_yaw=delta, time_allowance=Duration(sec=15))
        self.handle = self.wait(self.turner.send_goal_async(goal), 5)
        if not self.handle.accepted:
            raise RuntimeError('Collision-checked turn was rejected')
        self.report['motion_goal_sent'] = True
        future = self.handle.get_result_async()
        self.motion_future = future
        started = time.monotonic()
        self.wait_motion(future, 16)
        reply = future.result()
        self.handle = self.motion_future = None
        if reply.status != 4:
            raise RuntimeError('Collision-checked turn failed: ' + str(reply.result))
        self.spin(.7)
        self.fresh()
        error = math.atan2(math.sin(target - self.heading()), math.cos(target - self.heading()))
        record['turn'] = {'requested_rad': delta, 'seconds': time.monotonic() - started,
                          'action_status': reply.status, 'result': str(reply.result),
                          'heading_error_after_rad': error}
        print('TURN ' + json.dumps(record['turn']), flush=True)
        if reply.status != 4 or abs(error) > .35:
            raise RuntimeError('Turn did not align with the next coverage segment')

    def check_budget(self):
        if self.motion_started is not None and time.monotonic() - self.motion_started > self.args.max_seconds:
            raise RuntimeError('Total trial time limit reached')
        if self.odom_distance > self.args.max_length + .8:
            raise RuntimeError('Odometry travel limit reached')

    def finish(self):
        self.close_motor_gate()
        if self.zero:
            self.publish_stop()
        if self.handle is not None and self.handle.accepted:
            try:
                self.wait(self.handle.cancel_goal_async(), 3)
                self.spin(.3)
            except Exception as e:
                self.report['cancel_error'] = str(e)
        if self.zero:
            for _ in range(10):
                self.publish_stop()
                self.spin(.05)
        if self.managed:
            try:
                self.manage(1)
            except Exception as e:
                self.report['pause_error'] = str(e)
        if self.zero:
            for _ in range(10):
                self.publish_stop()
                self.spin(.05)
        self.spin(.5)
        self.trace_timer.cancel()
        self.report['map_trace'] = self.map_trace
        self.report['map_trace_tf_errors'] = self.trace_errors
        self.report['odom_trajectory_m'] = self.odom_distance
        if self.motion_started is not None:
            self.report['motion_and_cleanup_seconds'] = time.monotonic() - self.motion_started
        try:
            self.report['final_map_pose'] = {'xy': self.pose(), 'yaw': self.heading()}
        except Exception as exc:
            self.report['final_map_pose_error'] = str(exc)
        self.report['final_states'] = {}
        for name in ['amcl', 'controller_server', 'planner_server', 'collision_monitor', 'bt_navigator']:
            try:
                self.report['final_states'][name] = self.state(name)
            except Exception as exc:
                self.report['final_states'][name] = str(exc)
        if '/odom_raw' in self.latest:
            m, arrived = self.latest['/odom_raw']
            self.report['final_raw_velocity'] = {'linear': m.twist.twist.linear.x,
                'angular': m.twist.twist.angular.z, 'arrival_age_s': time.monotonic() - arrived}
        self.report['streams'] = {t: {'samples': len(a), 'max_gap_s': max(
            [y['t'] - x['t'] for x, y in zip(a, a[1:])], default=0)} for t, a in self.records.items()}
        self.report['raw_data'] = self.records
        self.args.output.parent.mkdir(parents=True, exist_ok=True)
        self.args.output.write_text(json.dumps(self.report, ensure_ascii=False, indent=2) + '\n')
        print('SAVED ' + str(self.args.output), flush=True)
        self.node.destroy_node()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--goal-x', type=float, required=True)
    parser.add_argument('--goal-y', type=float, required=True)
    parser.add_argument('--max-length', type=float, default=1.6)
    parser.add_argument('--max-seconds', type=float, default=50.)
    parser.add_argument('--extended-run', action='store_true',
        help='Allow up to 8 m / 240 s total; each straight request stays <= 2 m plus one dense edge')
    parser.add_argument('--require-full-plan', action='store_true',
        help='Refuse execution if the distance budget truncates the returned route')
    parser.add_argument('--execute', action='store_true')
    parser.add_argument('--output', type=Path, default=Path('/tmp') /
        ('ordered-coverage-' + datetime.now().strftime('%Y%m%d-%H%M%S') + '.json'))
    args = parser.parse_args()
    if not (math.isfinite(args.goal_x) and math.isfinite(args.goal_y)):
        parser.error('Require finite goal coordinates')
    try:
        trial_straight_limit(args.max_length, args.max_seconds, args.extended_run)
    except ValueError as exc:
        parser.error(str(exc))
    # Keep ROS alive while finally cancels actions and pauses navigation.
    # rclpy's default SIGINT handler shuts the context down before cleanup.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    def interrupt(signum, frame):
        raise KeyboardInterrupt('Interrupted by signal ' + str(signum))
    signal.signal(signal.SIGINT, interrupt)
    signal.signal(signal.SIGTERM, interrupt)
    trial = Trial(args)
    try:
        trial.run()
    except (Exception, KeyboardInterrupt) as exc:
        trial.report['error'] = str(exc) or type(exc).__name__
        print('STOP: ' + trial.report['error'], flush=True)
    finally:
        try:
            trial.finish()
        finally:
            rclpy.try_shutdown()
    return 1 if 'error' in trial.report else 0


if __name__ == '__main__':
    raise SystemExit(main())
