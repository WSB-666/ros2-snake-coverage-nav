"""Deterministic recovery gates; these tests never connect to ROS or a robot."""
import math
import unittest
from coverage_recovery import RecoveryWindow, check_localization, remaining_polyline


def pose(x=0., y=0., heading=0., raw_x=None, raw_y=None, raw_heading=None):
    return {'xy': [x, y], 'heading': heading,
            'raw_xy': [x if raw_x is None else raw_x, y if raw_y is None else raw_y],
            'raw_heading': heading if raw_heading is None else raw_heading}


class RecoveryWindowTest(unittest.TestCase):
    def test_sustained_advancing_samples_are_required(self):
        gate = RecoveryWindow(0.)
        self.assertFalse(gate.observe(1., [1., 1., 1., 1.]))
        self.assertFalse(gate.observe(2.49, [2., 2., 2., 2.]))
        self.assertTrue(gate.observe(2.5, [2.1, 2.1, 2.1, 2.1]))

    def test_old_burst_and_one_frozen_stream_do_not_unlock(self):
        gate = RecoveryWindow(0.)
        gate.observe(.1, [.1]*4)
        self.assertFalse(gate.observe(2., [2., 2., .1, 2.]))
        self.assertFalse(gate.observe(2.1, [.1]*4))  # timestamp regression resets window

    def test_another_stall_resets_stable_window(self):
        gate = RecoveryWindow(0.)
        gate.observe(.1, [.1]*4)
        gate.observe(1.5, None)
        self.assertFalse(gate.observe(1.6, [1.6]*4))
        self.assertFalse(gate.observe(3., [3.]*4))
        self.assertTrue(gate.observe(3.1, [3.1]*4))

    def test_clock_regression_and_invalid_stamps_reset_window(self):
        for stamps in [[.05]*4, [math.nan]*4, [math.inf]*4, [], [1.]*3]:
            with self.subTest(stamps=stamps):
                gate = RecoveryWindow(0.)
                gate.observe(.1, [.1]*4)
                self.assertFalse(gate.observe(2., stamps))
                self.assertIsNone(gate.stable_since)

    def test_timeout_includes_wait_for_cancel_and_checks(self):
        gate = RecoveryWindow(0.)
        self.assertFalse(gate.observe(9., [9.]*4))
        with self.assertRaisesRegex(RuntimeError, 'timed out'):
            gate.observe(10., [10.]*4)
        with self.assertRaises(RuntimeError):
            gate.check_deadline(10.1)


class LocalizationRecoveryTest(unittest.TestCase):
    def test_real_motion_with_distinct_map_and_odom_frames_is_allowed(self):
        before = pose(2., 3., math.pi/2, raw_x=0., raw_y=0., raw_heading=0.)
        after = pose(2., 3.1, math.pi/2, raw_x=.1, raw_y=0., raw_heading=0.)
        self.assertLess(check_localization(before, after)['map_odom_position_error_m'], 1e-8)

    def test_wrong_wall_or_heading_is_rejected(self):
        for after in [pose(.3, raw_x=0.), pose(heading=.5, raw_heading=0.), pose(math.nan)]:
            with self.subTest(after=after):
                with self.assertRaisesRegex(RuntimeError, 'inconsistently'):
                    check_localization(pose(), after)

    def test_angle_wrap_is_not_a_localization_jump(self):
        check_localization(pose(heading=math.pi-.01), pose(heading=-math.pi+.01))


class RemainingPathTest(unittest.TestCase):
    def setUp(self):
        self.points = [[i*.05, 0.] for i in range(21)]

    def test_resume_starts_at_projection_and_keeps_original_endpoint(self):
        result = remaining_polyline(self.points, [.327, .02], minimum=.25, maximum=.4)
        self.assertAlmostEqual(result['progress_m'], .327)
        self.assertEqual(result['points'][0], [.327, 0.])
        self.assertEqual(result['points'][-1], [1., 0.])
        self.assertAlmostEqual(result['remaining_length_m'], .673)
        self.assertEqual(result['points'][1:], self.points[7:])

    def test_off_path_and_unverified_forward_jump_are_rejected(self):
        for xy, low, high in [([.3, .11], 0., 1.), ([.8, 0.], .1, .4), ([.2, 0.], .5, 1.)]:
            with self.subTest(xy=xy):
                with self.assertRaises(RuntimeError):
                    remaining_polyline(self.points, xy, minimum=low, maximum=high)

    def test_turning_segment_keeps_corner_and_return_leg(self):
        result = remaining_polyline([[0., 0.], [.4, 0.], [.4, .2], [0., .2]], [.2, 0.], maximum=.3)
        self.assertEqual(result['points'], [[.2, 0.], [.4, 0.], [.4, .2], [0., .2]])

    def test_endpoint_and_duplicates_are_handled(self):
        result = remaining_polyline([[0., 0.], [0., 0.], [1., 0.]], [1., 0.])
        self.assertAlmostEqual(result['remaining_length_m'], 0.)
        self.assertEqual(result['points'][-1], [1., 0.])


if __name__ == '__main__':
    unittest.main()
