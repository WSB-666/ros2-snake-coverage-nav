#!/usr/bin/env python3
"""Reload this workspace's planner after a completed/cancelled simulation goal.

Pause Nav2, restart only planner_server, resume, then restore the saved map pose:
AMCL's set_initial_pose otherwise reapplies the origin on activation.
"""
import os
from pathlib import Path
import signal
import subprocess
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from lifecycle_msgs.srv import ChangeState
from nav2_msgs.srv import ManageLifecycleNodes, ClearEntireCostmap
from tf2_ros import Buffer, TransformListener

ROOT = Path(__file__).resolve().parents[2]


def main():
    (ROOT / 'validation/maintenance').mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = rclpy.create_node('reload_local_planner', parameter_overrides=[
        rclpy.parameter.Parameter('use_sim_time', value=True)])
    buffer = Buffer()
    listener = TransformListener(buffer, node)

    def spin(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.05)

    def request(type_, name, req):
        client = node.create_client(type_, name)
        assert client.wait_for_service(timeout_sec=10), name
        spin(.5)
        future = client.call_async(req)
        rclpy.spin_until_future_complete(node, future, timeout_sec=30)
        assert future.done(), name
        response = future.result()
        node.destroy_client(client)
        return response

    spin(2)
    saved = buffer.lookup_transform('map', 'base_footprint', rclpy.time.Time())
    pose_pub = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
    candidates = []
    for path in Path('/proc').iterdir():
        if not path.name.isdigit():
            continue
        try:
            args = (path / 'cmdline').read_bytes().split(b'\0')
            if args[0] == b'/opt/ros/jazzy/lib/nav2_planner/planner_server':
                # Only replace a planner launched with this workspace's params.
                if any(str(ROOT).encode() in arg for arg in args):
                    candidates.append(int(path.name))
        except (FileNotFoundError, PermissionError, ProcessLookupError):
            pass
    assert len(candidates) == 1, candidates
    req = ManageLifecycleNodes.Request()
    req.command = req.PAUSE
    assert request(ManageLifecycleNodes, '/lifecycle_manager_navigation/manage_nodes', req).success
    os.kill(candidates[0], signal.SIGINT)
    for _ in range(50):
        if not Path(f'/proc/{candidates[0]}').exists():
            break
        spin(.1)
    assert not Path(f'/proc/{candidates[0]}').exists()
    log = (ROOT / 'validation/maintenance/planner_reload.log').open('w')
    process = subprocess.Popen(['/opt/ros/jazzy/lib/nav2_planner/planner_server', '--ros-args',
        '--params-file', str(ROOT / 'src/robot_bringup/config/nav2_params.yaml'),
        '-p', 'use_sim_time:=true'], stdout=log, stderr=subprocess.STDOUT,
        start_new_session=True)
    spin(2)
    assert process.poll() is None
    req = ChangeState.Request()
    req.transition.id = 1
    assert request(ChangeState, '/planner_server/change_state', req).success
    req = ManageLifecycleNodes.Request()
    req.command = req.RESUME
    assert request(ManageLifecycleNodes, '/lifecycle_manager_navigation/manage_nodes', req).success
    pose = PoseWithCovarianceStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp.sec = 0  # Use latest odometry; the robot is parked throughout reload.
    pose.pose.pose.position.x = saved.transform.translation.x
    pose.pose.pose.position.y = saved.transform.translation.y
    pose.pose.pose.orientation = saved.transform.rotation
    pose.pose.covariance[0] = pose.pose.covariance[7] = .0025
    pose.pose.covariance[35] = .01
    pose_pub.publish(pose)
    spin(2)
    for topic in ['/global_costmap/clear_entirely_global_costmap',
                  '/local_costmap/clear_entirely_local_costmap']:
        request(ClearEntireCostmap, topic, ClearEntireCostmap.Request())
    spin(1)
    print(f'Reloaded planner PID {process.pid}, restored map pose '
          f'({pose.pose.pose.position.x:.3f}, {pose.pose.pose.position.y:.3f})', flush=True)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
