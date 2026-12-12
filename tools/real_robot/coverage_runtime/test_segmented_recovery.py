"""Exercise the real Trial recovery orchestration with mocked ROS endpoints.

Requires the sourced ROS Python environment; no rclpy.init, nodes, sockets,
services or actions are created. Virtual time makes all waits deterministic.
"""
from concurrent.futures import Future
import contextlib
import io
from types import SimpleNamespace as NS
import unittest
from unittest.mock import MagicMock, patch

import run_segmented_trial as rt
from coverage_recovery import FreshnessError, RecoveryWindow
from test_coverage_recovery import pose
from geometry_msgs.msg import PoseStamped, Twist, TransformStamped
from nav_msgs.msg import Path
from nav2_msgs.msg import CollisionMonitorState
from sensor_msgs.msg import LaserScan
from action_msgs.msg import GoalInfo
from unique_identifier_msgs.msg import UUID


def future(result):
    f = Future()
    f.set_result(result)
    return f


def path():
    result = Path()
    result.header.frame_id = 'map'
    for i in range(21):
        p = PoseStamped()
        p.header.frame_id = 'map'
        p.pose.position.x = i * .05
        p.pose.orientation.w = 1.
        result.poses.append(p)
    return result


class RecoveryOrchestrationTest(unittest.TestCase):
    def setUp(self):
        self.clock = 0.
        self.patchers = [patch.object(rt.time, 'monotonic', lambda: self.clock)]
        for p in self.patchers:
            p.start()
        self.output = contextlib.redirect_stdout(io.StringIO())
        self.output.__enter__()
        self.t = rt.Trial.__new__(rt.Trial)
        self.t.node = MagicMock()
        self.t.zero = MagicMock()
        self.t.motor_gate = None
        self.t.stop_input = MagicMock()
        self.t.statuses = {}
        self.t.node.get_name.return_value = 'ordered_coverage_trial'
        self.t.node.get_publishers_info_by_topic.side_effect = lambda topic: [NS(node_name={
            '/cmd_vel': 'ordered_coverage_trial', rt.GUARDED_VELOCITY_TOPIC: 'collision_monitor'}[topic])]
        self.t.handle = self.t.motion_future = None
        self.t.report = {'recoveries': []}
        self.t.checkpoint = pose(.2)
        self.t.check_budget = MagicMock()
        self.t.fresh = MagicMock()
        self.t.snapshot = MagicMock(return_value=pose(.35))
        self.t.alignment = MagicMock(return_value={'hits': 100, 'fraction_within_15cm': 1.})
        self.t.recovery_tick = self.tick
        self.t.recovery_observation = lambda: [self.clock]*4
        self.t.recovery_service = MagicMock(return_value=NS(current_state=NS(label='active')))
        self.t.verify_collision_config = MagicMock()
        self.t.recovery_obstacle_check = MagicMock(return_value={'remaining_path_valid': True})
        self.record = {'index': 2, 'target': [1., 0.], 'attempts': []}

    def tearDown(self):
        self.output.__exit__(None, None, None)
        for p in self.patchers:
            p.stop()

    def tick(self, window):
        self.clock += .1
        window.check_deadline(self.clock)
        self.t.check_budget()
        self.t.zero.publish(Twist())

    def recover(self):
        return self.t.recover(FreshnessError('stale imu'), self.record, path())

    def test_recovers_only_unfinished_part_after_stable_data(self):
        result = self.recover()
        self.assertGreaterEqual(self.clock, 1.5)
        self.assertAlmostEqual(result.poses[0].pose.position.x, .35)
        self.assertEqual(result.poses[-1].pose.position.x, 1.)
        self.assertEqual(self.record['index'], 2)
        self.assertEqual(self.t.report['recoveries'][0]['outcome'], 'ready_to_resume')
        self.assertGreater(self.t.zero.publish.call_count, 10)
        self.t.node.destroy_timer.assert_called_once()

    def test_intermittent_recovery_and_permanent_loss(self):
        self.t.recovery_observation = lambda: None
        with self.assertRaisesRegex(RuntimeError, 'timed out'):
            self.recover()
        self.assertEqual(self.t.report['recoveries'][0]['outcome'], 'failed_stopped')
        self.t.recovery_obstacle_check.assert_not_called()

    def test_total_time_budget_includes_recovery_wait(self):
        def budget():
            if self.clock > .5:
                raise RuntimeError('Total trial time limit reached')
        self.t.check_budget = budget
        with self.assertRaisesRegex(RuntimeError, 'Total trial'):
            self.recover()
        self.assertLess(self.clock, 1.)

    def test_total_retry_limit_never_resets(self):
        self.recover()
        self.recover()
        with self.assertRaisesRegex(RuntimeError, 'retry limit'):
            self.recover()
        self.assertEqual(len(self.t.report['recoveries']), 2)

    def test_bad_localization_alignment_or_inactive_safety_node_stays_stopped(self):
        for failure in ['pose', 'alignment', 'inactive']:
            with self.subTest(failure=failure):
                self.set_bad_check(failure)
                with self.assertRaises(RuntimeError):
                    self.recover()
                self.assertEqual(self.t.report['recoveries'][-1]['outcome'], 'failed_stopped')
                self.t.report['recoveries'].clear()

    def set_bad_check(self, failure):
        self.t.snapshot.return_value = pose(.8, raw_x=.2) if failure == 'pose' else pose(.35)
        self.t.alignment.return_value = {'hits': 100, 'fraction_within_15cm': .5 if failure == 'alignment' else 1.}
        self.t.recovery_service.return_value = NS(current_state=NS(label='inactive' if failure == 'inactive' else 'active'))

    def test_obstacle_failure_and_freshness_during_final_check_never_release_stop(self):
        self.t.recovery_obstacle_check.side_effect = RuntimeError('blocked')
        with self.assertRaisesRegex(RuntimeError, 'blocked'):
            self.recover()
        self.t.recovery_obstacle_check.side_effect = None
        self.t.recovery_obstacle_check.return_value = {}
        def observation():
            if self.t.recovery_obstacle_check.called:
                raise FreshnessError('stale again')
            return [self.clock]*4
        self.t.recovery_obstacle_check.reset_mock()
        self.t.recovery_observation = observation
        with self.assertRaisesRegex(FreshnessError, 'stale again'):
            self.recover()
        self.assertTrue(all(e['outcome'] == 'failed_stopped' for e in self.t.report['recoveries']))

    def test_cancel_requires_matching_ack_and_terminal_result(self):
        pending = Future()
        self.t.motion_future = pending
        cancel = future(NS(return_code=0, goals_canceling=[NS(goal_id=NS(uuid=[1]))]))
        self.t.handle = NS(accepted=True, goal_id=NS(uuid=[1]), cancel_goal_async=lambda: cancel)
        calls = []
        def wait(f, window, seconds=3.):
            calls.append(f)
            if f is pending:
                pending.set_result(NS(status=5))
            return f.result()
        self.t.recovery_wait = wait
        self.t.cancel_for_recovery(RecoveryWindow(0.))
        self.assertEqual(calls, [cancel, pending])
        self.assertIsNone(self.t.handle)
        self.assertIsNone(self.t.motion_future)

    def test_cancel_matches_actual_ros_uuid_arrays(self):
        for matching in [True, False]:
            with self.subTest(matching=matching):
                goal_id = UUID(uuid=list(range(16)))
                acknowledged = GoalInfo(goal_id=UUID(
                    uuid=list(range(16)) if matching else [0]*16))
                self.t.motion_future = pending = Future()
                response = NS(return_code=0, goals_canceling=[acknowledged])
                self.t.handle = NS(accepted=True, goal_id=goal_id,
                                   cancel_goal_async=lambda: future(response))
                def wait(f, window, seconds=3.):
                    if f is pending:
                        pending.set_result(NS(status=5))
                    return f.result()
                self.t.recovery_wait = wait
                if matching:
                    self.t.cancel_for_recovery(RecoveryWindow(0.))
                    self.assertIsNone(self.t.handle)
                    self.assertIsNone(self.t.motion_future)
                else:
                    with self.assertRaisesRegex(RuntimeError, 'not acknowledged'):
                        self.t.cancel_for_recovery(RecoveryWindow(0.))
                    self.assertIsNotNone(self.t.handle)
                    self.assertFalse(pending.done())

    def test_rejected_cancel_uncertain_state_and_aborted_action_cannot_retry(self):
        for mode in ['wrong_id', 'cancel_rejected', 'no_result', 'aborted']:
            with self.subTest(mode=mode):
                self.t.motion_future = future(NS(status=6)) if mode == 'aborted' else Future()
                response = NS(return_code=1 if mode == 'cancel_rejected' else 0,
                              goals_canceling=[NS(goal_id=NS(uuid=[2 if mode == 'wrong_id' else 1]))])
                self.t.handle = NS(accepted=True, goal_id=NS(uuid=[1]),
                                   cancel_goal_async=lambda: future(response))
                if mode == 'no_result':
                    self.t.motion_future = None
                with self.assertRaises(RuntimeError):
                    self.t.cancel_for_recovery(RecoveryWindow(self.clock))
                self.assertIsNotNone(self.t.handle)

    def test_cancel_ack_without_terminal_result_times_out(self):
        self.t.motion_future = Future()
        self.t.handle = NS(accepted=True, goal_id=NS(uuid=[1]), cancel_goal_async=lambda: future(
            NS(return_code=0, goals_canceling=[NS(goal_id=NS(uuid=[1]))])))
        with self.assertRaisesRegex(RuntimeError, 'operation timed out'):
            self.t.cancel_for_recovery(RecoveryWindow(0.))
        self.assertIsNotNone(self.t.handle)
        self.assertLess(self.clock, 3.2)

    def test_real_obstacle_gate_rejects_polygon_and_invalid_path(self):
        self.t.recovery_obstacle_check = rt.Trial.recovery_obstacle_check.__get__(self.t)
        scan = LaserScan()
        scan.header.frame_id = 'laser'
        scan.range_min, scan.range_max = .05, 5.
        scan.ranges = [.1, .1, .1]
        self.t.latest = {'/mapping/scan': (scan, 0.)}
        self.t.buffer = MagicMock()
        tr = TransformStamped()
        tr.transform.rotation.w = 1.
        self.t.buffer.lookup_transform.return_value = tr
        with self.assertRaisesRegex(RuntimeError, 'stop polygon'):
            self.t.recovery_obstacle_check(path(), RecoveryWindow(0.))
        scan.ranges = [1.]*3
        self.t.recovery_service.return_value = NS(is_valid=False)
        with self.assertRaisesRegex(RuntimeError, 'blocked'):
            self.t.recovery_obstacle_check(path(), RecoveryWindow(0.))
        state = CollisionMonitorState()
        state.action_type = CollisionMonitorState.STOP
        self.t.latest['/coverage/collision_state'] = (state, 0.)
        with self.assertRaisesRegex(RuntimeError, 'requests a stop'):
            self.t.recovery_obstacle_check(path(), RecoveryWindow(0.))

    def test_stationary_zero_is_sent_through_both_paths(self):
        self.t.publish_stop()
        self.t.zero.publish.assert_called_once()
        self.t.stop_input.publish.assert_called_once()
        for publisher in [self.t.zero, self.t.stop_input]:
            msg = publisher.publish.call_args.args[0]
            self.assertEqual(msg.linear.x + msg.angular.z, 0.)

    def test_busy_recovery_callbacks_cannot_flood_stop_commands(self):
        sent = []
        self.t.zero.publish.side_effect = lambda msg: sent.append(self.clock)
        def ready_callback(node, timeout_sec):
            self.clock += .0001
        window = RecoveryWindow(0.)
        with patch.object(rt.rclpy, 'spin_once', ready_callback):
            for _ in range(10000):
                rt.Trial.recovery_tick(self.t, window)
        self.assertEqual(sent[0], 0.)
        self.assertGreaterEqual(len(sent), 19)
        self.assertLessEqual(len(sent), 21)
        self.assertTrue(all(.05 <= b-a < .051 for a,b in zip(sent, sent[1:])))
        self.assertEqual(self.t.stop_input.publish.call_count, len(sent))

    def test_new_motion_action_or_motor_publisher_prevents_resume(self):
        self.t.statuses = {'spin': NS(status_list=[NS(status=2)])}
        with self.assertRaisesRegex(RuntimeError, 'Action still active'):
            self.recover()
        self.t.statuses = {}
        self.t.node.get_publishers_info_by_topic.side_effect = None
        self.t.node.get_publishers_info_by_topic.return_value = [NS(node_name='teleop')]
        with self.assertRaisesRegex(RuntimeError, 'ownership changed'):
            self.recover()

    def test_collision_geometry_and_timeouts_must_match_actual_monitor(self):
        params = [rt.GUARDED_VELOCITY_TOPIC, '[[0.2,0.16],[0.2,-0.16],[-0.16,-0.16],[-0.16,0.16]]',
                  3, 'stop', True, '/mapping/scan', .5]
        def response(settings):
            return NS(values=[rt.Parameter('p'+str(i), value=value).to_parameter_msg().value
                              for i, value in enumerate(settings)])
        rt.Trial.verify_collision_config(response(params))
        for index, bad in [(0, '/coverage/test_cmd_vel'), (1, '[]'), (2, 4),
                           (3, 'slowdown'), (4, False), (5, '/other_scan'), (6, 1.)]:
            with self.subTest(index=index):
                changed = params.copy()
                changed[index] = bad
                with self.assertRaisesRegex(RuntimeError, 'configuration differs'):
                    rt.Trial.verify_collision_config(response(changed))

    def test_actual_freshness_gate_rejects_old_bursts_and_future_tf(self):
        self.t.fresh = rt.Trial.fresh.__get__(self.t)
        self.t.pose = MagicMock(return_value=[0., 0.])
        def stamped(stamp):
            return NS(header=NS(stamp=NS(sec=int(stamp), nanosec=int((stamp-int(stamp))*1e9))))
        with patch.object(rt.time, 'time', lambda: 100.):
            self.t.latest = {t: (stamped(99.9), self.clock)
                for t in ['/scan', '/mapping/scan', '/imu', '/odom_raw']}
            self.t.fresh()
            self.t.latest['/imu'] = (stamped(98.), self.clock)
            with self.assertRaises(FreshnessError):
                self.t.fresh()
            self.t.pose = rt.Trial.pose.__get__(self.t)
            tr = TransformStamped()
            tr.header.stamp.sec = 101
            self.t.buffer = MagicMock()
            self.t.buffer.lookup_transform.return_value = tr
            with self.assertRaisesRegex(FreshnessError, 'invalid'):
                self.t.pose()

    def test_raw_sensor_and_smoother_must_both_be_stopped(self):
        self.t.recovery_observation = rt.Trial.recovery_observation.__get__(self.t)
        odom = rt.Odometry()
        odom.twist.twist.linear.x = .1
        self.t.latest = {t: (odom, self.clock)
            for t in ['/scan', '/mapping/scan', '/imu', '/odom_raw']}
        self.t.latest['/cmd_vel_smoothed'] = (Twist(), self.clock)
        self.assertIsNone(self.t.recovery_observation())
        odom.twist.twist.linear.x = 0.
        cmd = Twist()
        cmd.linear.x = .1
        self.t.latest['/cmd_vel_smoothed'] = (cmd, self.clock)
        self.assertIsNone(self.t.recovery_observation())
        self.t.latest['/cmd_vel_smoothed'] = (Twist(), self.clock)
        self.assertIsNotNone(self.t.recovery_observation())
        self.clock += .4
        self.assertIsNone(self.t.recovery_observation())

    def test_only_freshness_errors_enter_retry_not_controller_or_collision_failure(self):
        self.t.pose = lambda: [.2, 0.]
        self.t.remember_pose = MagicMock()
        self.t.align_heading = MagicMock()
        self.t.wait = lambda f, seconds: f.result()
        self.t.wait_motion = MagicMock(side_effect=RuntimeError('collision stop'))
        follower = MagicMock()
        handle = NS(accepted=True, get_result_async=lambda: future(NS(status=4, result='ok')))
        follower.send_goal_async.return_value = future(handle)
        self.t.recover = MagicMock()
        with self.assertRaisesRegex(RuntimeError, 'collision stop'):
            self.t.run_segment(follower, path(), self.record)
        self.t.recover.assert_not_called()
        self.assertEqual(follower.send_goal_async.call_count, 1)

    def test_segment_retry_keeps_target_and_never_replays_previous_segments(self):
        xy = [.2, 0.]
        self.t.pose = lambda: xy.copy()
        self.t.remember_pose = MagicMock()
        self.t.align_heading = MagicMock()
        self.t.spin = MagicMock()
        self.t.wait = lambda f, seconds: f.result()
        recovered = path()
        recovered.poses = recovered.poses[7:]
        def recovery(exc, record, original):
            xy[0] = .35
            return recovered
        self.t.recover = MagicMock(side_effect=recovery)
        count = 0
        def motion(f, seconds):
            nonlocal count
            count += 1
            if count == 1:
                raise FreshnessError('stale scan')
            xy[0] = 1.
        self.t.wait_motion = motion
        follower = MagicMock()
        follower.send_goal_async.side_effect = lambda goal: future(NS(
            accepted=True, get_result_async=lambda: future(NS(status=4, result='ok'))))
        self.t.run_segment(follower, path(), self.record)
        self.assertEqual(follower.send_goal_async.call_count, 2)
        first, retry = [c.args[0].path for c in follower.send_goal_async.call_args_list]
        self.assertEqual(first.poses[0].pose.position.x, 0.)
        self.assertAlmostEqual(retry.poses[0].pose.position.x, .35)
        self.assertEqual(first.poses[-1], retry.poses[-1])
        self.assertEqual(self.record['index'], 2)
        self.assertEqual(self.record['outcome'], 'reached_in_order')


if __name__ == '__main__':
    unittest.main()
