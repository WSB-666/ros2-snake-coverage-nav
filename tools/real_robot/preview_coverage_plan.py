#!/usr/bin/env python3
"""Request and retain a snake path preview. Never calls a motion action."""
import argparse
import json
from pathlib import Path
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, DurabilityPolicy
from nav2_msgs.action import ComputePathToPose
from lifecycle_msgs.srv import GetState, ChangeState
from lifecycle_msgs.msg import Transition
from nav_msgs.msg import Path as RosPath


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--goal-x', type=float, default=0.7)
    parser.add_argument('--goal-y', type=float, default=-0.8)
    parser.add_argument('--output', default='/tmp/real-snake-preview.json')
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node('request_snake_preview')
    client = ActionClient(node, ComputePathToPose, '/compute_path_to_pose')
    pub = node.create_publisher(RosPath, '/coverage/preview', QoSProfile(
        depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    try:
        state_client = node.create_client(GetState, '/planner_server/get_state')
        change_client = node.create_client(ChangeState, '/planner_server/change_state')
        if not state_client.wait_for_service(timeout_sec=10) or not change_client.wait_for_service(timeout_sec=10):
            raise RuntimeError('Planner lifecycle services are unavailable')
        state = state_client.call_async(GetState.Request())
        rclpy.spin_until_future_complete(node, state, timeout_sec=10)
        if not state.done():
            raise RuntimeError('Planner lifecycle query timed out')
        status = state.result().current_state.id
        for expected, transition in [(1, Transition.TRANSITION_CONFIGURE), (2, Transition.TRANSITION_ACTIVATE)]:
            if status != expected:
                continue
            change = ChangeState.Request()
            change.transition.id = transition
            future = change_client.call_async(change)
            rclpy.spin_until_future_complete(node, future, timeout_sec=20)
            if not future.done() or not future.result().success:
                raise RuntimeError('Planner lifecycle transition failed; check localization TF')
            status = 2 if expected == 1 else 3
        if status != 3:
            raise RuntimeError('Planner is not active')
        if not client.wait_for_server(timeout_sec=15):
            raise RuntimeError('Planner action is not available; initialize localization first')
        goal = ComputePathToPose.Goal()
        goal.goal.header.frame_id = 'map'
        goal.goal.header.stamp = node.get_clock().now().to_msg()
        goal.goal.pose.position.x = args.goal_x
        goal.goal.pose.position.y = args.goal_y
        goal.goal.pose.orientation.w = 1.0
        goal.planner_id = 'GridBased'
        goal.use_start = False
        request = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(node, request, timeout_sec=20)
        if not request.done() or not request.result().accepted:
            raise RuntimeError('Planner rejected request or timed out')
        future = request.result().get_result_async()
        rclpy.spin_until_future_complete(node, future, timeout_sec=45)
        if not future.done():
            request.result().cancel_goal_async()
            raise RuntimeError('Planner did not finish within 45 seconds')
        reply = future.result()
        if reply.status != 4 or not reply.result.path.poses:
            raise RuntimeError('Planning failed: ' + str(reply.result))
        path = reply.result.path
        points = [[p.pose.position.x, p.pose.position.y] for p in path.poses]
        length = sum(((b[0]-a[0])**2+(b[1]-a[1])**2)**0.5 for a,b in zip(points,points[1:]))
        Path(args.output).write_text(json.dumps({'frame':path.header.frame_id,
            'points':points,'length_m':length,'motion_requested':False},indent=2))
        node.get_logger().info(f'Preview ready: {len(points)} poses, {length:.2f}m. No motion requested.')
        pub.publish(path)
        # Retain the transient-local publisher for RViz and late subscribers.
        timer = node.create_timer(2.0, lambda: pub.publish(path))
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
