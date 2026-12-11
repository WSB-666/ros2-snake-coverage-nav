#!/usr/bin/env python3
"""Exercise the actual Nav2 monitor with delayed TF, obstacles and stale scans.

Synthetic data are restricted to an isolated DDS domain (60..99), never domain 49.
Source /opt/ros/jazzy/setup.bash before running with /usr/bin/python3.
"""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from lifecycle_msgs.srv import ChangeState
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

HERE = Path(__file__).resolve().parent


class Fixture(Node):
    def __init__(self):
        super().__init__('collision_timing_fixture')
        self.tf = TransformBroadcaster(self)
        self.static_tf = StaticTransformBroadcaster(self)
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'base_footprint'
        t.child_frame_id = 'laser_frame'
        t.transform.rotation.w = 1.0
        self.static_tf.sendTransform(t)
        self.scans = self.create_publisher(LaserScan, '/fixture/scan', qos_profile_sensor_data)
        self.velocity = self.create_publisher(Twist, '/fixture/input', 10)
        self.outputs = []
        self.create_subscription(Twist, '/fixture/output', self.outputs.append, 100)
        self.client = self.create_client(ChangeState, '/collision_monitor/change_state')
        self.obstacle = False
        self.scan_enabled = True
        self.scan_frame = 'laser_frame'
        self.create_timer(0.05, self.publish_sensors)
        self.create_timer(0.2, self.publish_velocity)

    def publish_sensors(self):
        now = self.get_clock().now()
        tf = TransformStamped()
        # 20 Hz TF, 40 ms acquisition delay: a realistic asynchronous pipeline.
        tf.header.stamp = (now - Duration(seconds=0.04)).to_msg()
        tf.header.frame_id = 'odom'
        tf.child_frame_id = 'base_footprint'
        tf.transform.rotation.w = 1.0
        self.tf.sendTransform(tf)
        if self.scan_enabled:
            scan = LaserScan()
            scan.header.stamp = (now - Duration(seconds=0.02)).to_msg()
            scan.header.frame_id = self.scan_frame
            scan.angle_min, scan.angle_max = -math.pi, math.pi
            scan.angle_increment = 2 * math.pi / 360
            scan.range_min, scan.range_max = 0.1, 8.0
            scan.ranges = [2.0] * 361
            if self.obstacle:
                for index in range(176, 185):
                    scan.ranges[index] = 0.15
            self.scans.publish(scan)

    def publish_velocity(self):
        msg = Twist()
        msg.linear.x = 0.08
        self.velocity.publish(msg)

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=min(0.02, max(0, end - time.monotonic())))

    def transition(self, transition_id):
        if not self.client.wait_for_service(timeout_sec=8.0):
            raise RuntimeError('collision_monitor lifecycle service unavailable')
        req = ChangeState.Request()
        req.transition.id = transition_id
        future = self.client.call_async(req)
        rclpy.spin_until_future_complete(self, future, timeout_sec=8.0)
        if not future.done() or not future.result().success:
            raise RuntimeError(f'lifecycle transition {transition_id} failed')

    def sample(self, settle=0.8, duration=1.0):
        self.spin_for(settle)
        self.outputs.clear()
        self.spin_for(duration)
        return {
            'messages': len(self.outputs),
            'moving': sum(abs(m.linear.x) > 0.001 for m in self.outputs),
            'stopped': sum(abs(m.linear.x) <= 0.001 and abs(m.angular.z) <= 0.001
                           for m in self.outputs),
        }


def run_case(tolerance, directory):
    log = directory / f'monitor_tolerance_{tolerance}.log'
    command = ['/opt/ros/jazzy/lib/nav2_collision_monitor/collision_monitor',
               '--ros-args', '--params-file', str(HERE / 'nav2.yaml'),
               '-p', f'transform_tolerance:={tolerance}',
               '-p', 'cmd_vel_in_topic:=/fixture/input',
               '-p', 'cmd_vel_out_topic:=/fixture/output',
               '-p', 'scan.topic:=/fixture/scan']
    fixture = None
    with log.open('w') as output:
        proc = subprocess.Popen(command, stdout=output, stderr=subprocess.STDOUT,
                                start_new_session=True)
        try:
            fixture = Fixture()
            fixture.transition(1)  # configure
            fixture.transition(3)  # activate
            result = {'clear_delayed_tf': fixture.sample(settle=0.8)}
            if tolerance > 0:
                fixture.obstacle = True
                result['obstacle'] = fixture.sample()
                fixture.obstacle = False
                result['clear_again'] = fixture.sample()
                fixture.scan_enabled = False
                result['scan_timeout'] = fixture.sample()
                fixture.scan_enabled = True
                result['scan_recovered'] = fixture.sample()
                fixture.scan_frame = 'missing_laser_frame'
                result['missing_tf'] = fixture.sample(settle=0.5, duration=0.8)
                fixture.scan_frame = 'laser_frame'
                result['tf_recovered'] = fixture.sample()
            result['log'] = str(log)
            return result
        finally:
            if fixture is not None:
                fixture.destroy_node()
            os.killpg(proc.pid, signal.SIGINT)
            try:
                proc.wait(timeout=4)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGKILL)
                proc.wait(timeout=2)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--domain', type=int, default=74)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    if not 60 <= args.domain <= 99:
        parser.error('synthetic sensor data require an isolated domain between 60 and 99')
    os.environ['ROS_DOMAIN_ID'] = str(args.domain)
    os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
    os.environ.pop('ROS_LOCALHOST_ONLY', None)
    directory = Path(tempfile.mkdtemp(prefix='coverage-collision-test-'))
    rclpy.init()
    try:
        baseline = run_case(0.0, directory)
        fixed = run_case(0.2, directory)
    finally:
        rclpy.try_shutdown()
    def stopped(sample):
        return sample['messages'] >= 2 and sample['moving'] == 0
    def moving(sample):
        return sample['messages'] >= 2 and sample['stopped'] == 0
    checks = {
        'reproduced_zero_tolerance_false_stop': stopped(baseline['clear_delayed_tf']),
        'delayed_tf_passes_with_wait': moving(fixed['clear_delayed_tf']),
        'obstacle_stops': stopped(fixed['obstacle']),
        'obstacle_clear_resumes': moving(fixed['clear_again']),
        'stale_scan_stops': stopped(fixed['scan_timeout']),
        'scan_recovery_resumes': moving(fixed['scan_recovered']),
        'missing_tf_stops': stopped(fixed['missing_tf']),
        'tf_recovery_resumes': moving(fixed['tf_recovered']),
    }
    report = {'domain': args.domain, 'baseline': baseline, 'fixed': fixed,
              'checks': checks, 'passed': all(checks.values())}
    text = json.dumps(report, indent=2)
    print(text)
    if args.output:
        args.output.write_text(text + '\n')
    raise SystemExit(0 if report['passed'] else 1)


if __name__ == '__main__':
    main()
