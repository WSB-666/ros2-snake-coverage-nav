#!/usr/bin/env python3
"""Exercise the real speed guard with synthetic sensors in an isolated ROS domain.
Never connects to the running simulator or moves its robot.
"""
import json
import math
import os
from pathlib import Path
import subprocess
import time

os.environ['ROS_DOMAIN_ID'] = '75'
import rclpy
from geometry_msgs.msg import TransformStamped, Twist, TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster

ROOT = Path(__file__).resolve().parents[2]

def main():
    (ROOT / 'validation/safety').mkdir(parents=True, exist_ok=True)
    rclpy.init()
    n = rclpy.create_node('verify_braking_guard')
    cmd_pub = n.create_publisher(Twist, '/cmd_vel', 10)
    scan_pub = n.create_publisher(LaserScan, '/scan', 10)
    odom_pub = n.create_publisher(Odometry, '/diff_drive_controller/odom', 10)
    tf_pub = TransformBroadcaster(n)
    static_pub = StaticTransformBroadcaster(n)
    static = TransformStamped()
    static.header.stamp = n.get_clock().now().to_msg()
    static.header.frame_id = 'base_footprint'
    static.child_frame_id = 'laser_link'
    static.transform.translation.x = 0.1
    static.transform.rotation.w = 1.0
    static_pub.sendTransform(static)
    output = []
    sub = n.create_subscription(TwistStamped, '/diff_drive_controller/cmd_vel',
        lambda m: output.append((time.monotonic(), m.twist.linear.x, m.twist.angular.z)), 10)
    log = (ROOT / 'validation/safety/braking_guard_ros.log').open('w')
    process = subprocess.Popen([str(ROOT / 'install/twist_converter/lib/twist_converter/twist_to_twist_stamped')],
        stdout=log, stderr=subprocess.STDOUT)
    results = []

    def trial(name, v=.3, w=0., point=None, sensors=True, command=True,
              invalid=False, missing_tf=False, measured=0., tf_lag=False):
        start = time.monotonic()
        while time.monotonic() - start < 1.2:
            stamp = n.get_clock().now()
            if sensors:
                tf = TransformStamped()
                tf.header.stamp = rclpy.time.Time(nanoseconds=stamp.nanoseconds - (50_000_000 if tf_lag else 0)).to_msg()
                tf.header.frame_id = 'odom'
                tf.child_frame_id = 'base_footprint'
                tf.transform.rotation.w = 1.
                tf_pub.sendTransform(tf)
                odom = Odometry()
                odom.header.stamp = stamp.to_msg()
                odom.twist.twist.linear.x = measured
                odom_pub.publish(odom)
                scan = LaserScan()
                scan.header.stamp = rclpy.time.Time(nanoseconds=stamp.nanoseconds - 40_000_000).to_msg()
                scan.header.frame_id = 'missing_laser' if missing_tf else 'laser_link'
                scan.angle_min = -math.pi
                scan.angle_increment = 2 * math.pi / 640
                scan.angle_max = scan.angle_min + 639 * scan.angle_increment
                scan.range_min = .05
                scan.range_max = 10.
                scan.ranges = [float('inf')] * 640
                if point:
                    x, y = point[0] - .1, point[1]
                    idx = round((math.atan2(y, x) - scan.angle_min) / scan.angle_increment) % 640
                    scan.ranges[idx] = math.hypot(x, y)
                if invalid:
                    scan.ranges[320] = float('nan')
                scan_pub.publish(scan)
            if command:
                msg = Twist()
                msg.linear.x = v
                msg.angular.z = w
                cmd_pub.publish(msg)
            rclpy.spin_once(n, timeout_sec=.02)
        values = [(x, y) for t, x, y in output if t > start + .9]
        assert values, f'{name}: no output'
        x = sum(p[0] for p in values) / len(values)
        y = sum(p[1] for p in values) / len(values)
        result = {'name': name, 'linear': x, 'angular': y}
        results.append(result)
        print(result, flush=True)
        return x, y

    try:
        # Allow discovery and initial transforms before assertions.
        trial('warmup')
        x, _ = trial('clear_cruise', point=(.8, 0))
        assert abs(x-.3) < .001
        x, _ = trial('slightly_late_tf_does_not_stutter', tf_lag=True)
        assert abs(x-.3) < .001
        x, _ = trial('late_tf_still_checks_obstacles', tf_lag=True, point=(.5, 0))
        assert .05 < x < .3
        x, _ = trial('frontal_fast_limited', point=(.5, 0))
        assert .05 < x < .3
        x, _ = trial('frontal_slow_allowed', v=.1, point=(.5, 0))
        assert abs(x-.1) < .001
        x, _ = trial('side_not_front', point=(0, .4))
        assert abs(x-.3) < .001
        x, _ = trial('reverse_limited', v=-.3, point=(-.5, 0))
        assert -.3 < x < -.05
        x, y = trial('curve_preserved', w=1., point=(.25, .36))
        assert 0 < x < .3 and abs(y/x - 1/.3) < .001
        x, y = trial('body_collision_stops', point=(.3, 0))
        assert x == y == 0
        x, y = trial('missing_tf_stops', missing_tf=True)
        assert x == y == 0
        x, y = trial('invalid_scan_stops', invalid=True)
        assert x == y == 0
        trial('fresh_before_sensor_timeout')
        x, y = trial('sensor_timeout_stops', sensors=False)
        assert x == y == 0
        trial('fresh_before_command_timeout')
        x, y = trial('command_timeout_stops', command=False)
        assert x == y == 0
        x, y = trial('measured_motion_guard', v=-.1, point=(.45, 0), measured=.3)
        assert x == y == 0
        x, y = trial('invalid_command_stops', v=float('nan'))
        assert x == y == 0
        (ROOT / 'validation/safety/braking_guard_ros.json').write_text(json.dumps(
            {'passed': True, 'results': results}, indent=2) + '\n')
    finally:
        process.terminate()
        process.wait(timeout=10)
        log.close()
        n.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
