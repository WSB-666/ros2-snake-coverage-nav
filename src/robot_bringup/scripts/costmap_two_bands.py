#!/usr/bin/env python3
"""Display two cost bands without changing the costmap used for navigation.

Nav2's OccupancyGrid conversion maps inscribed costs to 99 and lethal costs to
100. Keep actual obstacles in the base map, show 99 as red, and 1..98 as yellow.
"""
import copy

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from geometry_msgs.msg import Point
from nav_msgs.msg import OccupancyGrid
from map_msgs.msg import OccupancyGridUpdate
from visualization_msgs.msg import Marker, MarkerArray


class CostmapTwoBands(Node):
    def __init__(self):
        super().__init__('costmap_two_bands')
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.publisher = self.create_publisher(MarkerArray, '/costmap_two_bands', latched)
        self.full_sub = self.create_subscription(OccupancyGrid, '/global_costmap/costmap',
                                                 self.full_map, latched)
        self.update_sub = self.create_subscription(OccupancyGridUpdate,
                                                   '/global_costmap/costmap_updates',
                                                   self.update_map, 10)
        self.grid = None
        self.dirty = False
        self.timer = self.create_timer(0.5, self.publish)

    def full_map(self, grid):
        if (len(grid.data) != grid.info.width * grid.info.height or
                grid.info.resolution <= 0):
            return
        self.grid = grid
        self.dirty = True

    def update_map(self, update):
        grid = self.grid
        if (grid is None or update.header.frame_id != grid.header.frame_id or
                update.x + update.width > grid.info.width or
                update.y + update.height > grid.info.height or
                len(update.data) != update.width * update.height):
            return
        for row in range(update.height):
            start = (update.y + row) * grid.info.width + update.x
            source = row * update.width
            grid.data[start:start + update.width] = update.data[source:source + update.width]
        grid.header.stamp = update.header.stamp
        self.dirty = True

    def publish(self):
        if self.grid is None or not self.dirty:
            return
        grid = self.grid
        markers = []
        for index, color in enumerate(((0.90, 0.12, 0.12, 0.85), (1.0, 0.78, 0.12, 0.65))):
            marker = Marker()
            marker.header.frame_id = grid.header.frame_id
            marker.header.stamp = self.get_clock().now().to_msg()
            marker.ns = 'obstacle_bands'
            marker.id = index
            marker.type = Marker.CUBE_LIST
            marker.pose = copy.deepcopy(grid.info.origin)
            marker.pose.position.z += 0.015
            marker.scale.x = marker.scale.y = grid.info.resolution
            marker.scale.z = 0.005
            marker.color.r, marker.color.g, marker.color.b, marker.color.a = color
            markers.append(marker)
        for index, value in enumerate(grid.data):
            if value == 99:
                target = markers[0]
            elif 0 < value < 99:
                target = markers[1]
            else:
                continue
            point = Point()
            point.x = (index % grid.info.width + 0.5) * grid.info.resolution
            point.y = (index // grid.info.width + 0.5) * grid.info.resolution
            target.points.append(point)
        for marker in markers:
            marker.action = Marker.ADD if marker.points else Marker.DELETE
        self.publisher.publish(MarkerArray(markers=markers))
        self.dirty = False


def main():
    rclpy.init()
    node = CostmapTwoBands()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
