#!/usr/bin/env python3
"""Bounded ordered FollowPath trial on an already running, localized Nav2 stack.

Preview is the default. --execute enables physical motion only when the existing
collision monitor outputs /cmd_vel. No sensor timestamps or collision settings
are changed. The stack is paused at exit; localization remains running.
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
from nav2_msgs.srv import ManageLifecycleNodes
from nav_msgs.msg import Odometry, OccupancyGrid, Path as RosPath
from rcl_interfaces.srv import GetParameters, SetParametersAtomically
from rclpy.parameter import Parameter
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan, Imu
from tf2_ros import Buffer, TransformListener

from coverage_segments import split_segments, path_prefix, trial_straight_limit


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
            'execute': args.execute, 'motion_goal_sent': False, 'segments': []}

        self.handle = None
        self.managed = False
        self.zero = None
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
        tr = self.buffer.lookup_transform('map', 'base_footprint', rclpy.time.Time())
        age = time.time() - tr.header.stamp.sec - tr.header.stamp.nanosec / 1e9
        if age > .25:
            raise RuntimeError('Localization TF is stale')
        return [tr.transform.translation.x, tr.transform.translation.y]

    def heading(self):
        self.pose()  # also check TF freshness
        tr = self.buffer.lookup_transform('map', 'base_footprint', rclpy.time.Time())
        return yaw(tr.transform.rotation)

    def fresh(self):
        for topic in ['/scan', '/mapping/scan', '/imu', '/odom_raw']:
            if topic not in self.latest:
                raise RuntimeError('No sensor data: ' + topic)
            msg, arrived = self.latest[topic]
            age = time.time() - msg.header.stamp.sec - msg.header.stamp.nanosec / 1e9
            if time.monotonic() - arrived > .5 or not -.05 <= age <= .5:
                raise RuntimeError('Stale or invalid sensor time: ' + topic)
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
            request = GetParameters.Request(names=['cmd_vel_out_topic'])
            response = self.service(GetParameters, '/collision_monitor/get_parameters', request)
            if not response.values or response.values[0].string_value != '/cmd_vel':
                raise RuntimeError('Existing stack is not configured for physical motion')
            pubs = self.node.get_publishers_info_by_topic('/cmd_vel')
            if len(pubs) != 1 or pubs[0].node_name != 'collision_monitor':
                raise RuntimeError('Unexpected motor command publishers')
            self.configure_goal_tolerance()
            self.zero = self.node.create_publisher(Twist, '/cmd_vel', 10)
        self.managed = True
        self.manage(2)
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
        self.sample_map_trace()
        for index, segment in enumerate(segments):
            self.check_budget()
            self.fresh()
            subpath = copy.deepcopy(path)
            subpath.poses = subpath.poses[segment.start:segment.end + 1]
            # Map path coordinates are static geometry, not sensor samples. Use
            # the latest map/odom relation when checking the endpoint, rather
            # than freezing it at the planner's original creation time.
            subpath.header.stamp.sec = subpath.header.stamp.nanosec = 0
            for p in subpath.poses:
                p.header.frame_id = subpath.header.frame_id
                p.header.stamp.sec = p.header.stamp.nanosec = 0
            target = position(subpath.poses[-1].pose)
            before = self.pose()
            record = {'index': index, 'start': segment.start, 'end': segment.end,
                      'planned_length_m': segment.length, 'target': target, 'pose_before': before}
            self.report['segments'].append(record)
            # A very short cell connector may already lie entirely inside the
            # position tolerance. Never skip a folded leg merely because its end is close.
            if all(math.dist(before, p) <= .08 for p in points[segment.start:segment.end + 1]):
                record.update(outcome='already_within_8cm', endpoint_error_m=math.dist(before, target))
                continue
            for i, p in enumerate(subpath.poses):
                other = subpath.poses[min(i + 1, len(subpath.poses) - 1)]
                if i == len(subpath.poses) - 1:
                    a, b = subpath.poses[-2], p
                else:
                    a, b = p, other
                theta = math.atan2(b.pose.position.y - a.pose.position.y, b.pose.position.x - a.pose.position.x)
                p.pose.orientation.x = p.pose.orientation.y = 0.
                p.pose.orientation.z, p.pose.orientation.w = math.sin(theta / 2), math.cos(theta / 2)
            self.align_heading(yaw(subpath.poses[0].pose.orientation), record)
            goal = FollowPath.Goal(path=subpath, controller_id='FollowPath',
                goal_checker_id='general_goal_checker', progress_checker_id='progress_checker')
            self.handle = self.wait(follower.send_goal_async(goal), 5)
            if not self.handle.accepted:
                raise RuntimeError('Controller rejected segment')
            self.report['motion_goal_sent'] = True
            result_future = self.handle.get_result_async()
            started = time.monotonic()
            record['started'] = started
            self.wait_motion(result_future, 22)
            reply = result_future.result()
            self.handle = None
            # Allow the smoother to stop and AMCL's transform publication to settle
            # before independent verification. Never waive a failed endpoint.
            self.spin(.7)
            self.fresh()
            after = self.pose()
            error = math.dist(after, target)
            record.update(seconds=time.monotonic() - started, action_status=reply.status,
                          action_result=str(reply.result), pose_after=after, endpoint_error_m=error)
            if reply.status != 4:
                raise RuntimeError('Segment controller failed: ' + str(reply.result))
            if error > .10:
                raise RuntimeError('Controller success did not satisfy endpoint verification')
            record['outcome'] = 'reached_in_order'
            print('SEGMENT ' + json.dumps(record), flush=True)
        self.report['ordered_prefix_completed'] = True

    def wait_motion(self, future, limit):
        started = time.monotonic()
        self.stopped_at = None
        while not future.done():
            rclpy.spin_once(self.node, timeout_sec=.02)
            self.fresh()
            self.check_budget()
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
        started = time.monotonic()
        self.wait_motion(future, 16)
        reply = future.result()
        self.handle = None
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
        if self.handle is not None and self.handle.accepted:
            try:
                self.wait(self.handle.cancel_goal_async(), 3)
                self.spin(.3)
            except Exception as e:
                self.report['cancel_error'] = str(e)
        if self.zero:
            for _ in range(10):
                self.zero.publish(Twist())
                self.spin(.05)
        if self.managed:
            try:
                self.manage(1)
            except Exception as e:
                self.report['pause_error'] = str(e)
        if self.zero:
            for _ in range(10):
                self.zero.publish(Twist())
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
