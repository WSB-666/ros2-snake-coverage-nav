#!/usr/bin/env python3
"""Draw the exact occupied-cell boundaries without changing map geometry."""
from copy import deepcopy
import cv2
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


def readable_geometry(values, resolution):
    """Trace occupied/free interfaces; simplify within 0.8 cell, display only."""
    occupied = values >= 65
    free = (values >= 0) & (values < 25)
    edges = set()
    h, w = values.shape
    for y, x in np.argwhere(occupied):
        # Only the observed free-space side of a wall is an interior boundary.
        for dx, dy, a, b in (
            (0, -1, (x, y), (x+1, y)),
            (0, 1, (x, y+1), (x+1, y+1)),
            (-1, 0, (x, y), (x, y+1)),
            (1, 0, (x+1, y), (x+1, y+1)),
        ):
            nx, ny = x+dx, y+dy
            if 0 <= nx < w and 0 <= ny < h and free[ny, nx]:
                edges.add(tuple(sorted((a, b))))
    adjacency = {}
    for a, b in edges:
        adjacency.setdefault(a, set()).add(b)
        adjacency.setdefault(b, set()).add(a)
    remaining = set(edges)
    lines = []
    while remaining:
        # Start at an endpoint/branch first so separate surfaces stay separate.
        seed = min(remaining)
        start = next((v for v in seed if len(adjacency[v]) != 2), seed[0])
        path = [start]
        current = start
        while True:
            choices = sorted(v for v in adjacency[current]
                             if tuple(sorted((current, v))) in remaining)
            if not choices:
                break
            nxt = choices[0]
            remaining.remove(tuple(sorted((current, nxt))))
            path.append(nxt)
            current = nxt
            if current == start or len(adjacency[current]) != 2:
                break
        if len(path) < 2:
            continue
        closed = path[0] == path[-1]
        original = np.asarray(path[:-1] if closed else path, dtype=np.float32)
        approx = cv2.approxPolyDP(original.reshape(-1, 1, 2), 0.8, closed)[:, 0, :]
        # Tiny obstacles must not collapse to a line or a single vertex.
        if len(approx) < (3 if closed else 2):
            approx = original
        pairs = list(zip(approx[:-1], approx[1:]))
        if closed:
            pairs.append((approx[-1], approx[0]))
        lines.extend(((a * resolution, b * resolution) for a, b in pairs))
    return occupied.astype(np.uint8), lines


class MapOutlineVisuals(Node):
    def __init__(self):
        super().__init__('real_robot_map_outline_visuals')
        self.declare_parameter('exact_cell_edges', False)
        self.exact_edges = self.get_parameter('exact_cell_edges').value
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.background = self.create_publisher(OccupancyGrid, '/real_robot/outline_map', qos)
        self.outlines = self.create_publisher(MarkerArray, '/real_robot/map_outlines', qos)
        self.create_subscription(OccupancyGrid, '/map', self.receive, qos)

    def receive(self, message):
        w, h, res = message.info.width, message.info.height, message.info.resolution
        if not w or not h or res <= 0 or len(message.data) != w * h:
            return
        values = np.asarray(message.data, dtype=np.int16).reshape(h, w)
        geometry = outline_geometry if self.exact_edges else readable_geometry
        mask, segments = geometry(values, res)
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
