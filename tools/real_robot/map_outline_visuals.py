#!/usr/bin/env python3
"""Display-only map cleanup and closed outlines; never use as a navigation map."""
from copy import deepcopy
import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Point
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from visualization_msgs.msg import Marker, MarkerArray


def outline_geometry(values, resolution, minimum_cells=12, simplify_m=0.10):
    """Join only small gaps and discard tiny components in a separate view."""
    occupied = np.uint8(values >= 65)
    # One cell on either side: avoid aggressive filling across wide openings.
    closed = cv2.morphologyEx(occupied, cv2.MORPH_CLOSE,
                             np.ones((3, 3), np.uint8), borderType=cv2.BORDER_CONSTANT,
                             borderValue=0)
    closed = np.maximum(closed, occupied)
    count, labels, stats, _ = cv2.connectedComponentsWithStats(closed, connectivity=8)
    keep = np.zeros(count, dtype=np.uint8)
    for label in range(1, count):
        if stats[label, cv2.CC_STAT_AREA] >= minimum_cells:
            keep[label] = 1
    mask = keep[labels]
    # Double resolution so even a one-cell-wide wall has a closed perimeter.
    dense = np.repeat(np.repeat(mask, 2, axis=0), 2, axis=1)
    contours, _ = cv2.findContours(dense, cv2.RETR_LIST, cv2.CHAIN_APPROX_SIMPLE)
    loops = []
    for contour in contours:
        approx = cv2.approxPolyDP(contour, simplify_m * 2 / resolution, True)
        if len(approx) < 3:
            approx = contour
        if len(approx) >= 3:
            loops.append((approx[:, 0, :].astype(float) + 0.5) * resolution / 2)
    return mask, loops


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
        mask, loops = outline_geometry(values, res)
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
        marker.scale.x = 0.04
        marker.color.r, marker.color.g, marker.color.b, marker.color.a = .88, .93, 1., 1.
        # Empty points replace old outlines too, so cleared obstacles do not linger.
        for loop in loops:
            for index in range(len(loop)):
                for xy in (loop[index], loop[(index + 1) % len(loop)]):
                    marker.points.append(Point(x=float(xy[0]), y=float(xy[1]), z=.04))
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
