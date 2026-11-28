#!/usr/bin/env python3
"""Headless Nav2 plugin check. Starts no simulator and sends no velocity commands."""
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import sys
import time
import yaml

# Isolate the check from any desktop navigation session.
os.environ['ROS_DOMAIN_ID'] = '74'
os.environ['ROS_LOCALHOST_ONLY'] = '1'
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid
from nav2_msgs.action import ComputePathToPose
from lifecycle_msgs.srv import ChangeState
from sensor_msgs.msg import LaserScan
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster

ROOT = Path(__file__).resolve().parents[2]
OUTPUT = ROOT / 'validation/planning'
OUTPUT.mkdir(exist_ok=True)

def main():
    with tempfile.TemporaryDirectory(prefix='snake_verify_') as temp:
        config = yaml.safe_load((ROOT / 'src/robot_bringup/config/nav2_params.yaml').read_text())
        for item in config.values():
            if 'ros__parameters' in item:
                item['ros__parameters']['use_sim_time'] = False
            for child in item.values():
                if isinstance(child, dict) and 'ros__parameters' in child:
                    child['ros__parameters']['use_sim_time'] = False
        params = Path(temp) / 'params.yaml'
        params.write_text(yaml.safe_dump(config))
        label = 'actual_map' if '--actual-map' in sys.argv else 'obstacle'
        if '--map-file' in sys.argv:
            label = Path(sys.argv[sys.argv.index('--map-file') + 1]).stem
        if '--label' in sys.argv:
            label = sys.argv[sys.argv.index('--label') + 1]
            assert Path(label).name == label
        log = (OUTPUT / (label + '_nav2_check.log')).open('w')
        proc = subprocess.Popen([
            '/opt/ros/jazzy/lib/nav2_planner/planner_server', '--ros-args',
            '--params-file', str(params)], stdout=log, stderr=log, start_new_session=True)
        rclpy.init()
        n = rclpy.create_node('obstacle_planner_verifier')
        try:
            def spin(seconds):
                end = time.monotonic() + seconds
                while time.monotonic() < end:
                    rclpy.spin_once(n, timeout_sec=0.05)

            def result(future, seconds=15):
                rclpy.spin_until_future_complete(n, future, timeout_sec=seconds)
                if not future.done():
                    raise RuntimeError('ROS request timed out; see validation/nav2_obstacle_check.log')
                return future.result()

            qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
            pub = n.create_publisher(OccupancyGrid, '/map', qos)
            scan_pub = n.create_publisher(LaserScan, '/scan', 10)
            tf = StaticTransformBroadcaster(n)
            transform = TransformStamped()
            transform.header.frame_id = 'map'
            transform.child_frame_id = 'base_footprint'
            transform.transform.rotation.w = 1.0
            transform.header.stamp = n.get_clock().now().to_msg()
            tf.sendTransform(transform)
            grid = OccupancyGrid()
            grid.header.frame_id = 'map'
            W, H, RES, OX, OY = 80, 60, 0.1, -4.0, -3.0
            if '--actual-map' in sys.argv:
                from PIL import Image
                folder = ROOT / 'src/robot_bringup/maps'
                metadata_path = Path(sys.argv[sys.argv.index('--map-file') + 1]) if '--map-file' in sys.argv else folder / 'robot_maps.yaml'
                metadata = yaml.safe_load(metadata_path.read_text())
                image = Image.open(metadata_path.parent / metadata['image']).convert('L')
                W, H = image.size
                RES = metadata['resolution']
                OX, OY = metadata['origin'][:2]
                pixels = list(image.getdata())
                costs = []
                for y in range(H):
                    for x in range(W):
                        occupancy = 1.0 - pixels[(H - 1 - y) * W + x] / 255.0
                        costs.append(100 if occupancy > metadata['occupied_thresh'] else
                                     (0 if occupancy < metadata['free_thresh'] else -1))
            else:
                costs = [0] * (W * H)
                for y in range(H):
                    for x in range(W):
                        if x in (0, W - 1) or y in (0, H - 1) or (47 <= x <= 53 and 24 <= y <= 35):
                            costs[y * W + x] = 100
            grid.info.resolution = RES
            grid.info.width, grid.info.height = W, H
            grid.info.origin.position.x, grid.info.origin.position.y = OX, OY
            grid.info.origin.orientation.w = 1.0

            def publish():
                grid.header.stamp = n.get_clock().now().to_msg()
                grid.data = costs
                pub.publish(grid)
                scan = LaserScan()
                scan.header.stamp = grid.header.stamp
                scan.header.frame_id = 'base_footprint'
                scan.angle_min, scan.angle_max, scan.angle_increment = -math.pi, math.pi, math.pi / 180
                scan.range_min, scan.range_max = 0.1, 10.0
                # Empty observations: static map is the source of obstacles here.
                scan.ranges = [float('inf')] * 361
                scan_pub.publish(scan)

            n.create_timer(0.2, publish)
            publish()
            client = n.create_client(ChangeState, '/planner_server/change_state')
            if not client.wait_for_service(timeout_sec=10):
                raise RuntimeError('Planner service not available')
            for transition in (1, 3):
                req = ChangeState.Request()
                req.transition.id = transition
                assert result(client.call_async(req)).success, f'Transition {transition} failed'
            spin(2)
            action = ActionClient(n, ComputePathToPose, '/compute_path_to_pose')
            assert action.wait_for_server(timeout_sec=5)

            def plan(start=None):
                goal = ComputePathToPose.Goal()
                goal.goal.header.frame_id = 'map'
                goal.goal.pose.position.x, goal.goal.pose.position.y = 2.5, 1.5
                goal.goal.pose.orientation.w = 1.0
                goal.planner_id = 'GridBased'
                if start is not None:
                    goal.use_start = True
                    goal.start.header.frame_id = 'map'
                    goal.start.pose.position.x, goal.start.pose.position.y = start
                    goal.start.pose.orientation.w = 1.0
                handle = result(action.send_goal_async(goal))
                assert handle.accepted
                response = result(handle.get_result_async(), 30)
                assert response.status == 4, f'Planning failed: {response}'
                return [(p.pose.position.x, p.pose.position.y) for p in response.result.path.poses]

            def validate(path):
                assert len(path) > 10
                # Independent footprint-vs-cell-square check along each edge.
                for i, (x, y) in enumerate(path):
                    ax, ay = path[i - 1] if i else (x, y)
                    distance = math.hypot(x - ax, y - ay)
                    assert distance <= 0.15, f'Discontinuous edge: {distance}'
                    for sample in range(5):
                        t = sample / 4
                        px, py = ax + (x - ax) * t, ay + (y - ay) * t
                        cx, cy = int((px - OX) / RES), int((py - OY) / RES)
                        for my in range(max(0, cy - int(0.35 / RES) - 2), min(H, cy + int(0.35 / RES) + 3)):
                            for mx in range(max(0, cx - int(0.35 / RES) - 2), min(W, cx + int(0.35 / RES) + 3)):
                                if costs[my * W + mx] == 0:
                                    continue
                                left, bottom = OX + mx * RES, OY + my * RES
                                dx = max(left - px, 0, px - (left + RES))
                                dy = max(bottom - py, 0, py - (bottom + RES))
                                assert math.hypot(dx, dy) >= 0.35 - 1e-6, 'Footprint collision'

            first = plan()
            validate(first)
            again = plan()
            validate(again)
            assert first == again, 'Stationary replanning changed/reset the route'
            # Insert an obstacle directly on a future section of the original route.
            selected = next((p for p in first[len(first)//3:] if math.hypot(*p) > 1.5), None)
            assert selected is not None
            cx, cy = int((selected[0] - OX) / RES), int((selected[1] - OY) / RES)
            for y in range(max(1, cy - 1), min(H - 1, cy + 2)):
                for x in range(max(1, cx - 1), min(W - 1, cx + 2)):
                    costs[y * W + x] = 100
            publish()
            spin(3)
            second = plan()
            validate(second)
            assert second != first, 'Route did not respond to new obstacle'
            remaining = []
            for step in (5, 10, 15):
                advanced = plan(second[step])
                validate(advanced)
                assert advanced[-1] == second[-1], 'Replanning reset the coverage endpoint'
                assert len(advanced) < len(second), 'Replanning discarded progress'
                assert advanced[1] == second[step], 'Replanning returned toward an old starting point'
                remaining.append(len(advanced))
            record = {'status': 'passed', 'first_path_points': len(first),
                      'replanned_path_points': len(second),
                      'inserted_obstacle_center': selected,
                      'validated_clearance_m': 0.35,
                      'checks': ['Nav2 plugin load', 'continuous collision-free path',
                                 'stationary replan preserves progress', 'new obstacle triggers safe replan',
                                 'simulated advancement does not restart at the corner'],
                      'motion_tested': False, 'simulated_progress_path_lengths': remaining}
            (OUTPUT / (label + '_check.json')).write_text(json.dumps(record, indent=2) + '\n')
            (OUTPUT / (label + '_paths.json')).write_text(json.dumps({'before': first, 'after': second,
                'costs': costs, 'width': W, 'height': H, 'resolution': RES, 'origin': [OX, OY]}))
            print(json.dumps(record, indent=2), flush=True)
        finally:
            n.destroy_node()
            rclpy.shutdown()
            os.killpg(proc.pid, signal.SIGINT)
            try:
                proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGKILL)
                proc.wait(timeout=5)
            log.close()

if __name__ == '__main__':
    main()
