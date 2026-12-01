#!/usr/bin/env python3
"""Read-only mapping aids: locator, odometry trail, and measured map statistics."""
from collections import deque
import fcntl
import json
import math
import os
from pathlib import Path
import time

import rclpy
from geometry_msgs.msg import Point, TransformStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener
from visualization_msgs.msg import Marker, MarkerArray


def map_metrics(msg):
    resolution = msg.info.resolution
    known = sum(cell >= 0 for cell in msg.data)
    free = sum(0 <= cell < 25 for cell in msg.data)
    return {'width_m': msg.info.width * resolution,
            'height_m': msg.info.height * resolution,
            'known_m2': known * resolution ** 2,
            'free_m2': free * resolution ** 2}


class Trail:
    """Downsample positions; exclude resets/jumps from both distance and lines."""
    def __init__(self):
        self.segments = deque(maxlen=4000)
        self.previous = None
        self.frame = None
        self.distance = 0.0
        self.resets = 0

    def add(self, x, y, stamp, frame):
        current = (x, y, stamp)
        if not all(math.isfinite(v) for v in current):
            return
        if self.previous is None or frame != self.frame:
            if self.previous is not None:
                self.segments.clear()
                self.resets += 1
            self.frame = frame
            self.previous = current
            return
        px, py, pt = self.previous
        delta = math.hypot(x - px, y - py)
        dt = stamp - pt
        if dt < 0 or delta > max(0.4, 0.6 * max(dt, 0.0)):
            self.previous = current
            self.resets += 1
        elif delta >= 0.02:
            self.segments.append(((px, py), (x, y)))
            self.distance += delta
            self.previous = current


class MappingVisuals(Node):
    def __init__(self):
        super().__init__('real_robot_mapping_visuals')
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.markers = self.create_publisher(MarkerArray, '/real_robot/display_markers', qos)
        self.stats = self.create_publisher(String, '/real_robot/mapping_status', qos)
        self.create_subscription(OccupancyGrid, '/map', self.map_callback, qos)
        self.create_subscription(Odometry, '/odom', self.odom_callback, qos_profile_sensor_data)
        self.create_subscription(Imu, '/imu', self.imu_callback, qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan', self.scan_callback, qos_profile_sensor_data)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.display_frames = TransformBroadcaster(self)
        self.metrics = None
        self.baseline_area = None
        self.odom_at = None
        self.map_center = None
        self.scan_at = None
        self.scan_delay = None
        self.imu_samples = deque()
        self.trail = Trail()
        self.create_timer(0.2, self.refresh)

    def map_callback(self, msg):
        self.metrics = map_metrics(msg)
        # OccupancyGrid origin can be rotated, even though SLAM normally uses zero yaw.
        q = msg.info.origin.orientation
        yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
        dx, dy = self.metrics['width_m'] / 2, self.metrics['height_m'] / 2
        self.map_center = (msg.info.origin.position.x + math.cos(yaw)*dx - math.sin(yaw)*dy,
                           msg.info.origin.position.y + math.sin(yaw)*dx + math.cos(yaw)*dy)
        if self.baseline_area is None:
            self.baseline_area = self.metrics['known_m2']

    def odom_callback(self, msg):
        self.odom_at = time.monotonic()
        p = msg.pose.pose.position
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
        self.trail.add(p.x, p.y, stamp, msg.header.frame_id)

    def imu_callback(self, msg):
        now = time.monotonic()
        q = msg.orientation
        yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
        self.imu_samples.append((now, yaw))
        while self.imu_samples and now - self.imu_samples[0][0] > 10:
            self.imu_samples.popleft()

    def scan_callback(self, msg):
        self.scan_at = time.monotonic()
        self.scan_delay = (self.get_clock().now() - Time.from_msg(msg.header.stamp)).nanoseconds / 1e9

    def display_frame(self, child, x, y):
        """Display-only frame; never alters map/odom/base transforms."""
        tf = TransformStamped()
        tf.header.frame_id = 'map'
        tf.header.stamp = self.get_clock().now().to_msg()
        tf.child_frame_id = child
        tf.transform.translation.x = float(x)
        tf.transform.translation.y = float(y)
        # Identity rotation keeps the map orientation fixed while the view follows.
        tf.transform.rotation.w = 1.0
        return tf

    def marker(self, number, kind, frame, color, lifetime=0.8):
        marker = Marker()
        marker.header.frame_id = frame
        # Use latest TF so the locator tracks the displayed robot continuously.
        marker.ns = 'mapping_aids'
        marker.id = number
        marker.type = kind
        marker.pose.orientation.w = 1.0
        marker.frame_locked = True
        marker.color.r, marker.color.g, marker.color.b, marker.color.a = color
        marker.lifetime = Duration(seconds=lifetime).to_msg()
        return marker

    def refresh(self):
        now = time.monotonic()
        fresh = self.odom_at is not None and now - self.odom_at < 1.0
        pose_text = '位置：等待有效地图定位'
        items = []
        frames = []
        if self.map_center:
            frames.append(self.display_frame('rviz_map_center', *self.map_center))
        try:
            tf = self.buffer.lookup_transform('map', 'base_footprint', Time())
            tf_age = (self.get_clock().now() - Time.from_msg(tf.header.stamp)).nanoseconds / 1e9
            if fresh and -1.0 < tf_age < 1.0:
                p, q = tf.transform.translation, tf.transform.rotation
                frames.append(self.display_frame('rviz_follow', p.x, p.y))
                yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
                pose_text = f'位置：x {p.x:.2f} m，y {p.y:.2f} m，朝向 {math.degrees(yaw):.0f}°'
                arrow = self.marker(0, Marker.ARROW, 'base_footprint', (1.0, 0.36, 0.02, 1.0))
                arrow.pose.position.x = -0.15
                arrow.pose.position.z = 0.35
                arrow.scale.x, arrow.scale.y, arrow.scale.z = 0.85, 0.22, 0.25
                items.append(arrow)
                # Enlarged schematic locator, not a collision/safety footprint.
                outline = self.marker(1, Marker.LINE_STRIP, 'base_footprint', (0.02, 0.25, 0.8, 1.0))
                outline.scale.x = 0.055
                outline.points = [Point(x=x, y=y, z=0.3) for x,y in
                                  [(-0.35,-0.28),(0.35,-0.28),(0.35,0.28),(-0.35,0.28),(-0.35,-0.28)]]
                items.append(outline)
                text = self.marker(2, Marker.TEXT_VIEW_FACING, 'base_footprint', (0.05, 0.15, 0.85, 1.0))
                text.pose.position.y = -0.6
                text.pose.position.z = 0.4
                text.scale.z = 0.28
                text.text = 'ROBOT'
                items.append(text)
                body = self.marker(4, Marker.CUBE, 'base_footprint', (0.10, 0.55, 0.95, 0.8))
                body.pose.position.z = 0.23
                body.scale.x, body.scale.y, body.scale.z = 0.7, 0.56, 0.03
                items.append(body)
        except TransformException:
            pass
        if frames:
            self.display_frames.sendTransform(frames)
        # Metric reference near the lower left in the default follow view.
        if fresh and len(frames) == 2:
            ruler = self.marker(5, Marker.LINE_LIST, 'rviz_follow', (0.1, 0.25, 0.65, 1.0))
            ruler.scale.x = 0.04
            ruler.points = [Point(x=x, y=y, z=0.4) for x,y in
                            [(-2.8,-2.8),(-1.8,-2.8),(-2.8,-2.7),(-2.8,-2.9),(-1.8,-2.7),(-1.8,-2.9)]]
            items.append(ruler)
            label = self.marker(6, Marker.TEXT_VIEW_FACING, 'rviz_follow', (0.1, 0.25, 0.65, 1.0))
            label.pose.position.x, label.pose.position.y, label.pose.position.z = -2.3, -2.5, 0.4
            label.scale.z, label.text = 0.22, '1 m'
            items.append(label)
        if self.trail.segments:
            trail = self.marker(3, Marker.LINE_LIST, self.trail.frame, (0.0, 0.75, 0.85, 1.0), 2.0)
            trail.scale.x = 0.06
            trail.points = [Point(x=x, y=y, z=0.18) for segment in self.trail.segments for x,y in segment]
            items.append(trail)
        self.markers.publish(MarkerArray(markers=items))
        metrics = self.metrics
        if metrics:
            summary = (f"地图边界：{metrics['width_m']:.2f} × {metrics['height_m']:.2f} m；"
                       f"已观测：{metrics['known_m2']:.1f} m²\n"
                       f"本次新增：{metrics['known_m2']-self.baseline_area:+.1f} m²；"
                       f"本次轨迹路程：{self.trail.distance:.2f} m\n{pose_text}")
        else:
            summary = f'等待地图数据\n本次轨迹路程：{self.trail.distance:.2f} m\n{pose_text}'
        scan_fresh = self.scan_at is not None and now - self.scan_at < 1.0
        recent_imu = [yaw for timestamp, yaw in self.imu_samples if now - timestamp < 10]
        yaw_span = None
        if recent_imu:
            relative_yaws = [math.atan2(math.sin(yaw-recent_imu[0]), math.cos(yaw-recent_imu[0])) for yaw in recent_imu]
            yaw_span = math.degrees(max(relative_yaws)-min(relative_yaws))
        # This is measured orientation change, not an automatic drift diagnosis.
        health = {'odom_fresh': fresh, 'scan_fresh': scan_fresh,
                  'scan_delay_s': self.scan_delay, 'imu_yaw_span_10s_deg': yaw_span}
        summary += '\n数据：' + ('雷达在线' if scan_fresh else '等待雷达') + '，' + ('里程计在线' if fresh else '等待里程计')
        msg = String()
        msg.data = json.dumps({'summary': summary, 'map': metrics,
                               'trail_distance_m': self.trail.distance,
                               'odom_discontinuities': self.trail.resets,
                               'health': health}, ensure_ascii=False)
        self.stats.publish(msg)


def main():
    domain = os.environ.get('ROS_DOMAIN_ID', '0')
    lock_path = Path(os.environ.get('XDG_RUNTIME_DIR', '/tmp')) / f'microros-v2-visuals-{domain}.lock'
    with lock_path.open('w') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            print('Mapping visual aids already running.', flush=True)
            return
        rclpy.init()
        node = MappingVisuals()
        try:
            rclpy.spin(node)
        except KeyboardInterrupt:
            pass
        finally:
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
