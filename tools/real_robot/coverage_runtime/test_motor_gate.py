"""Regression tests for motor stop and reopen, without creating ROS nodes."""
from concurrent.futures import Future
import unittest
from unittest.mock import Mock, patch

from geometry_msgs.msg import Twist

from motor_gate import MotorGate
from run_segmented_trial import Trial


class MotorGateTest(unittest.TestCase):
    def test_late_command_cannot_override_stop_or_reappear_on_reopen(self):
        output = Mock()
        gate = MotorGate(output)
        turn = Twist()
        turn.angular.z = .5
        gate.receive(turn, {'source_timestamp': 20})
        output.assert_not_called()
        with patch('motor_gate.time.time_ns', side_effect=[21, 90]):
            gate.open()
            gate.receive(turn, {'source_timestamp': 22})
            gate.close()
            gate.receive(turn, {'source_timestamp': 71})
            gate.open()
            gate.receive(turn, {'source_timestamp': 71})
            self.assertEqual([c.args[0].angular.z for c in output.call_args_list], [.5, 0.])
            gate.receive(turn, {'source_timestamp': 91})
        self.assertEqual([c.args[0].angular.z for c in output.call_args_list], [.5, 0., .5])

    def test_motion_error_closes_gate_before_returning_to_cancellation(self):
        trial = Trial.__new__(Trial)
        trial.verify_velocity_ownership = Mock()
        trial.fresh = Mock()
        output = Mock()
        trial.motor_gate = MotorGate(output)
        trial.monitor_motion = Mock(side_effect=RuntimeError('lost odometry'))
        with self.assertRaisesRegex(RuntimeError, 'lost odometry'):
            trial.wait_motion(Future(), 2.)
        late = Twist()
        late.linear.x = .15
        trial.motor_gate.receive(late, {'source_timestamp': 10**30})
        self.assertEqual([c.args[0].linear.x for c in output.call_args_list], [0.])
