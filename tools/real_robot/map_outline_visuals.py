#!/usr/bin/env python3
"""Draw the exact occupied-cell boundaries without changing map geometry."""
from copy import deepcopy
import numpy as np
import rclpy
from geometry_msgs.msg import Point
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from visualization_msgs.msg import Marker, MarkerArray


def outline_geometry(values, resolution):
    """Merge collinear cell edges only; retain gaps, thin objects and holes."""
    occupied = np.uint8(values >= 65)
    padded = np.pad(occupied, 1)
    horizontal = padded[1:, 1:-1] != padded[:-1, 1:-1]
    vertical = padded[1:-1, 1:] != padded[1:-1, :-1]
    segments = []
    for y, row in enumerate(horizontal):
        changes = np.flatnonzero(np.diff(np.pad(row.astype(np.int8), 1)))
        for x0, x1 in changes.reshape(-1, 2):
            segments.append(((x0 * resolution, y * resolution),
                             (x1 * resolution, y * resolution)))
    for x, column in enumerate(vertical.T):
        changes = np.flatnonzero(np.diff(np.pad(column.astype(np.int8), 1)))
        for y0, y1 in changes.reshape(-1, 2):
            segments.append(((x * resolution, y0 * resolution),
                             (x * resolution, y1 * resolution)))
    return occupied, segments


class MapOutlineVisuals(Node):
    def __init__(self):
        super().__init__('real_robot_map_outline_visuals')
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.background = self.create_publisher(OccupancyGrid, '/real_robot/outline_map', qos)
        self.outlines = self.create_publisher(MarkerArray, '/real_robot/map_outlines', qos)
        self.create_subscription(OccupancyGrid, '/map', self.receive, qos)

    def receive(self, message):
        w, h, res = message.info.width, message.info.height, message.info.resolution
        if not w or not h or res <= 0 or len(message.data) != w * h:
            return
        values = np.asarray(message.data, dtype=np.int16).reshape(h, w)
        mask, segments = outline_geometry(values, res)
        view = deepcopy(message)
        pixels = np.where(values < 0, -1, 0).astype(np.int8)
        pixels[mask != 0] = 100
        view.data = pixels.ravel().tolist()
        self.background.publish(view)

        marker = Marker()
        marker.header = message.header
        marker.ns = 'display_map_outlines'
        marker.id = 0
        marker.type = Marker.LINE_LIST
        marker.pose = deepcopy(message.info.origin)
        marker.scale.x = 0.015
        marker.color.r, marker.color.g, marker.color.b, marker.color.a = .88, .93, 1., 1.
        # Empty points replace old outlines too, so cleared obstacles do not linger.
        for segment in segments:
            for x, y in segment:
                marker.points.append(Point(x=float(x), y=float(y), z=.04))
        self.outlines.publish(MarkerArray(markers=[marker]))


def main():
    rclpy.init()
    node = MapOutlineVisuals()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
