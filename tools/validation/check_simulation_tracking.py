#!/usr/bin/env python3
"""Run a bounded coverage trial on the already running simulator, then cancel it."""
import json
import argparse
import math
from pathlib import Path
import threading
import time
import yaml
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from gz.transport13 import Node as GzNode
from gz.msgs10.pose_v_pb2 import Pose_V

ROOT = Path(__file__).resolve().parents[2]

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--duration', type=float, default=120.0)
    parser.add_argument('--output', default='tracking_trial.json')
    parser.add_argument('--observe-only', action='store_true',
                        help='Observe current motion without sending or cancelling goals')
    parser.add_argument('--goal-x', type=float, default=2.0)
    parser.add_argument('--goal-y', type=float, default=2.0)
    args = parser.parse_args()
    (ROOT / 'validation/simulation').mkdir(parents=True, exist_ok=True)
    assert 0 < args.duration <= 600
    assert Path(args.output).name == args.output, 'Output must be a filename'
    config = yaml.safe_load((ROOT / 'src/robot_bringup/config/nav2_params.yaml').read_text())
    controller = config['controller_server']['ros__parameters']
    assert controller['odom_topic'] == '/diff_drive_controller/odom', 'Odometry topic mismatch'
    assert controller['FollowPath']['lookahead_dist'] > controller['goal_checker']['xy_goal_tolerance'], \
        'RPP lookahead must exceed goal tolerance to avoid premature final rotation'
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    n = rclpy.create_node('coverage_tracking_trial')
    lock = threading.Lock()
    truth = None
    distance = 0.0
    rotation = 0.0
    cmd = (0.0, 0.0)
    odom = (0.0, 0.0)
    guarded_cmd = (0.0, 0.0)
    min_obstacle_distance = float('inf')
    scan_count = 0
    samples = []

    def poses(m):
        nonlocal truth, distance, rotation
        for p in m.pose:
            if p.name != 'mobile_robot':
                continue
            pose = (p.position.x, p.position.y, 2 * math.atan2(p.orientation.z, p.orientation.w))
            with lock:
                if truth is not None:
                    distance += math.hypot(pose[0] - truth[0], pose[1] - truth[1])
                    rotation += abs(math.atan2(math.sin(pose[2] - truth[2]), math.cos(pose[2] - truth[2])))
                truth = pose

    def commands(m):
        nonlocal cmd
        cmd = (m.linear.x, m.angular.z)

    def guarded_commands(m):
        nonlocal guarded_cmd
        guarded_cmd = (m.twist.linear.x, m.twist.angular.z)

    def odometry(m):
        nonlocal odom
        odom = (m.twist.twist.linear.x, m.twist.twist.angular.z)

    def scans(m):
        nonlocal min_obstacle_distance, scan_count
        scan_count += 1
        for i, r in enumerate(m.ranges):
            if math.isfinite(r) and m.range_min <= r <= m.range_max:
                a = m.angle_min + i * m.angle_increment
                # Default URDF places the laser 0.1m in front of base_link.
                center_distance = math.hypot(0.1 + r * math.cos(a), r * math.sin(a))
                min_obstacle_distance = min(min_obstacle_distance, center_distance)

    gz = GzNode()
    assert gz.subscribe(Pose_V, '/world/empty/dynamic_pose/info', poses)
    subscriptions = [n.create_subscription(Twist, '/cmd_vel', commands, 10),
                     n.create_subscription(Odometry, '/diff_drive_controller/odom', odometry, 10),
                     n.create_subscription(TwistStamped, '/diff_drive_controller/cmd_vel', guarded_commands, 10),
                     n.create_subscription(LaserScan, '/scan', scans, qos_profile_sensor_data)]
    client = ActionClient(n, NavigateToPose, '/navigate_to_pose')
    handle = None
    started = time.monotonic()
    try:
        action_result = None
        if not args.observe_only:
            assert client.wait_for_server(timeout_sec=15), 'NavigateToPose not available'
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = 'map'
            goal.pose.pose.position.x = args.goal_x
            goal.pose.pose.position.y = args.goal_y
            goal.pose.pose.orientation.w = 1.0
            future = client.send_goal_async(goal)
            rclpy.spin_until_future_complete(n, future, timeout_sec=10)
            assert future.done() and future.result().accepted, 'Navigation goal rejected'
            handle = future.result()
            action_result = handle.get_result_async()
        started = time.monotonic()
        last_sample = -1.0
        next_report = 15
        while time.monotonic() - started < args.duration:
            rclpy.spin_once(n, timeout_sec=0.05)
            elapsed = time.monotonic() - started
            if elapsed - last_sample >= 0.5:
                with lock:
                    point = truth
                    traveled, turned = distance, rotation
                samples.append({'t': elapsed, 'truth': point, 'distance': traveled,
                                'rotation': turned, 'cmd': cmd, 'guarded_cmd': guarded_cmd, 'odom': odom})
                last_sample = elapsed
            if elapsed >= next_report:
                print(json.dumps({'seconds': round(elapsed), 'distance_m': round(distance, 2),
                                  'rotation_rad': round(rotation, 2), 'pose': truth,
                                  'cmd': cmd, 'min_obstacle_distance_m': round(min_obstacle_distance, 3)}), flush=True)
                next_report += 15
            if action_result is not None and action_result.done():
                print('Navigation ended with status', action_result.result().status, flush=True)
                break
            if min_obstacle_distance < 0.29:
                print('Stopping: obstacle entered the conservative robot envelope', flush=True)
                break
        record = {'duration_s': time.monotonic() - started, 'distance_m': distance,
                  'rotation_rad': rotation, 'min_obstacle_center_distance_m': min_obstacle_distance,
                  'scan_messages': scan_count, 'samples': samples,
                  'action_status': ('observed_existing_navigation' if args.observe_only else
                                    action_result.result().status if action_result.done() else 'cancelled_after_trial')}
        (ROOT / 'validation/simulation' / args.output).write_text(json.dumps(record, indent=2))
        print('Recorded validation/simulation/' + args.output, flush=True)
    finally:
        if handle is not None:
            future = handle.cancel_goal_async()
            rclpy.spin_until_future_complete(n, future, timeout_sec=5)
            end = time.monotonic() + 1
            while time.monotonic() < end:
                rclpy.spin_once(n, timeout_sec=0.1)
        gz.unsubscribe('/world/empty/dynamic_pose/info')
        n.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
