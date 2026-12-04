#!/usr/bin/env python3
"""Reject invalid sensor timestamps; never fabricate acquisition times."""
from collections import Counter
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, Imu
from nav_msgs.msg import Odometry


class StampGate:
    def __init__(self):
        self.last = None

    def check(self, stamp, now):
        if not -0.2 <= now - stamp <= 1.0:
            return 'outside_time_window'
        if self.last is not None and stamp <= self.last:
            return 'non_increasing'
        self.last = stamp
        return None


class SensorTimeGuard(Node):
    def __init__(self):
        super().__init__('sensor_time_guard')
        self.counts = Counter()
        self.subscriptions_kept = []
        for topic, message_type in [('scan', LaserScan), ('imu', Imu), ('odom_raw', Odometry)]:
            publisher = self.create_publisher(message_type, '/mapping/' + topic, qos_profile_sensor_data)
            gate = StampGate()
            def receive(msg, topic=topic, publisher=publisher, gate=gate):
                stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
                now = self.get_clock().now().nanoseconds / 1e9
                reason = gate.check(stamp, now)
                self.counts[topic + ':' + (reason or 'accepted')] += 1
                if reason is None:
                    publisher.publish(msg)
            self.subscriptions_kept.append(self.create_subscription(
                message_type, '/' + topic, receive, qos_profile_sensor_data))
        self.create_timer(5.0, self.report)

    def report(self):
        self.get_logger().info('Cumulative sensor timestamp counts: ' + str(dict(self.counts)))


def main():
    rclpy.init()
    node = SensorTimeGuard()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
