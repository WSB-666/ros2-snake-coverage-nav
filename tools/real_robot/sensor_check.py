#!/usr/bin/env python3
"""Bounded read-only sensor check; receive rate is not lidar rotation rate."""
import argparse
import json
import math
import time
from pathlib import Path

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan


class SensorCheck(Node):
    def __init__(self):
        super().__init__('real_robot_sensor_check')
        self.stats = {}
        self.subscriptions_kept = [
            self.create_subscription(kind, topic,
                                     lambda msg, topic=topic: self.receive(topic, msg),
                                     qos_profile_sensor_data)
            for topic, kind in [('/scan', LaserScan), ('/imu', Imu),
                                ('/odom_raw', Odometry)]
        ]

    def receive(self, topic, msg):
        now = time.monotonic()
        entry = self.stats.setdefault(topic, {'count': 0, 'first': now})
        entry['count'] += 1
        entry['last'] = now
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        entry['stamp_age_s'] = self.get_clock().now().nanoseconds * 1e-9 - stamp
        entry['frame_id'] = msg.header.frame_id
        if topic == '/scan':
            valid = [r for r in msg.ranges
                     if math.isfinite(r) and msg.range_min <= r <= msg.range_max]
            entry['latest'] = {
                'beams': len(msg.ranges), 'valid_beams': len(valid),
                'below_min_positive': sum(0 < r < msg.range_min for r in msg.ranges),
                'zero_beams': sum(r == 0 for r in msg.ranges),
                'range_min_m': msg.range_min, 'range_max_m': msg.range_max,
                'nearest_valid_m': min(valid) if valid else None,
                'scan_time_s': msg.scan_time, 'time_increment_s': msg.time_increment,
            }
        elif topic == '/odom_raw':
            p, v = msg.pose.pose.position, msg.twist.twist
            entry['latest'] = {'x_m': p.x, 'y_m': p.y,
                               'vx_m_s': v.linear.x, 'wz_rad_s': v.angular.z}
        else:
            q = msg.orientation
            entry['latest'] = {'quaternion_norm': math.sqrt(
                q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w),
                'orientation_covariance_0': msg.orientation_covariance[0]}

    def report(self):
        now = time.monotonic()
        topics = {}
        for topic in ('/scan', '/imu', '/odom_raw'):
            item = self.stats.get(topic)
            if item is None:
                topics[topic] = {'status': 'missing', 'count': 0}
                continue
            span = item['last'] - item['first']
            age = now - item['last']
            topics[topic] = {
                'status': 'live' if item['count'] >= 2 and age < 1 else 'stale',
                'count': item['count'], 'last_receive_age_s': round(age, 3),
                'receive_hz': round((item['count'] - 1) / span, 2) if span > 0 else None,
                'stamp_age_at_receive_s': item['stamp_age_s'],
                'frame_id': item['frame_id'], 'latest': item['latest'],
            }
        return {'topics': topics, 'cmd_vel_publishers': [
            {'name': p.node_name, 'namespace': p.node_namespace}
            for p in self.get_publishers_info_by_topic('/cmd_vel')]}


def positive_seconds(value):
    result = float(value)
    if not math.isfinite(result) or not 2 <= result <= 60:
        raise argparse.ArgumentTypeError('采样时间应为 2～60 秒')
    return result


def json_safe(value):
    if isinstance(value, float) and not math.isfinite(value):
        return None
    if isinstance(value, dict):
        return {k: json_safe(v) for k, v in value.items()}
    if isinstance(value, list):
        return [json_safe(v) for v in value]
    return value


def main():
    parser = argparse.ArgumentParser(description='只读检测雷达、IMU、里程计的新鲜度')
    parser.add_argument('--seconds', type=positive_seconds, default=8)
    parser.add_argument('--output', type=Path, help='可选：保存 JSON 报告')
    args = parser.parse_args()
    rclpy.init(args=[])
    node = SensorCheck()
    print(f'采样 {args.seconds:g} 秒；不发布控制指令。', flush=True)
    try:
        end = time.monotonic() + args.seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
        report = json_safe(node.report())
        for topic, item in report['topics'].items():
            label = {'live': '持续更新', 'missing': '未收到', 'stale': '数据不足或已中断'}[item['status']]
            print(f"{topic}: {label}，{item['count']} 条，接收频率 {item.get('receive_hz', '—')} Hz")
        print('速度指令发布节点：' + json.dumps(report['cmd_vel_publishers'], ensure_ascii=False))
        print('持续更新只表示通信正常，不能证明测距或定位准确；接收频率不是雷达转速。')
        if args.output:
            args.output.parent.mkdir(parents=True, exist_ok=True)
            args.output.write_text(json.dumps(report, ensure_ascii=False, indent=2,
                                              allow_nan=False) + '\n')
            print(f'报告：{args.output.resolve()}')
        return 0 if all(x['status'] == 'live' for x in report['topics'].values()) else 2
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
