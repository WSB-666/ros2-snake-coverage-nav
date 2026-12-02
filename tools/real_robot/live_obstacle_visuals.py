#!/usr/bin/env python3
"""Highlight measured nearby laser returns; never modify a map or command motion."""
import math

import rclpy
from geometry_msgs.msg import Point
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from visualization_msgs.msg import Marker, MarkerArray


def nearby_geometry(scan, maximum_range=2.5, maximum_gap=0.10):
    """Connect only consecutive, nearby valid beams; never bridge missing returns."""
    points, segments = [], []
    previous = None
    for index, distance in enumerate(scan.ranges):
        if not math.isfinite(distance) or not scan.range_min <= distance <= min(scan.range_max, maximum_range):
            previous = None
            continue
        angle = scan.angle_min + index * scan.angle_increment
        current = (distance * math.cos(angle), distance * math.sin(angle))
        points.append(current)
        if previous is not None and math.dist(previous, current) <= maximum_gap:
            segments.extend((previous, current))
        previous = current
    return points, segments


class LiveObstacleVisuals(Node):
    def __init__(self):
        super().__init__('real_robot_live_obstacle_visuals')
        self.declare_parameter('maximum_range', 8.0)
        self.maximum_range = float(self.get_parameter('maximum_range').value)
        self.publisher = self.create_publisher(MarkerArray, '/real_robot/live_obstacle_returns', 1)
        self.create_subscription(LaserScan, '/scan', self.receive, qos_profile_sensor_data)

    def receive(self, scan):
        points, segments = nearby_geometry(scan, self.maximum_range)
        # A continuous surface needs one line, not a sphere on every beam.
        # Preserve isolated returns: a thin obstacle may produce only one hit.
        connected = set(segments)
        isolated = [point for point in points if point not in connected]
        items = []
        for number, kind, geometry, size in [(0, Marker.SPHERE_LIST, isolated, .025),
                                             (1, Marker.LINE_LIST, segments, .025)]:
            marker = Marker()
            marker.header = scan.header
            marker.ns = 'live_measured_returns'
            marker.id, marker.type = number, kind
            marker.pose.orientation.w = 1.0
            # Keep the original measurement frame and time. RViz resolves the
            # historical transform; points do not move with the current robot pose.
            marker.frame_locked = False
            marker.scale.x = marker.scale.y = marker.scale.z = size
            marker.color.r, marker.color.g, marker.color.b, marker.color.a = 1.0, .12, .02, 1.0
            marker.lifetime = Duration(seconds=.4).to_msg()
            marker.points = [Point(x=x, y=y, z=.12) for x,y in geometry]
            items.append(marker)
        self.publisher.publish(MarkerArray(markers=items))


def main():
    rclpy.init()
    node = LiveObstacleVisuals()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
