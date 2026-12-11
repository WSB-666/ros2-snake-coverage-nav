"""Regression checks for close folds and ordered edge preservation."""
import math
import unittest
from coverage_segments import split_segments, path_prefix, trial_straight_limit


class SegmentationTest(unittest.TestCase):
    def test_fold_is_not_one_near_goal_request(self):
        p = [(0, 0), (0, -.3), (0, -.6), (.05, -.6), (.05, -.3), (.05, 0)]
        segments = split_segments(p)
        self.assertEqual([(s.start, s.end) for s in segments], [(0, 2), (2, 3), (3, 5)])
        self.assertAlmostEqual(sum(s.length for s in segments), 1.25)

    def test_all_edges_in_order_despite_duplicates(self):
        p = [(0, 0), (0, 0), (.2, 0), (.4, 0), (.4, 0), (.4, .2), (.4, .4), (.2, .4)]
        s = split_segments(p, max_length=.3)
        edges = [i for segment in s for i in range(segment.start, segment.end)]
        self.assertEqual(edges, list(range(len(p) - 1)))
        self.assertAlmostEqual(sum(x.length for x in s), sum(math.dist(a, b) for a, b in zip(p, p[1:])))
        self.assertTrue(all(x.length > 0 for x in s))

    def test_180_degree_reversal_always_splits(self):
        s = split_segments([(0, 0), (.3, 0), (0, 0)])
        self.assertEqual([(x.start, x.end) for x in s], [(0, 1), (1, 2)])

    def test_dense_straight_line_is_bounded(self):
        s = split_segments([(i * .05, 0) for i in range(31)])
        self.assertTrue(all(x.length <= .55 + .05 + 1e-9 for x in s))
        self.assertAlmostEqual(sum(x.length for x in s), 1.5)

    def test_continuous_run_preserves_reversal_and_lane_change(self):
        # Real trial pattern: a long straight run, a retraced connector,
        # then a lane change. Only the artificial straight-line stop goes away.
        p = [(0, -i * .05) for i in range(19)]
        p += [(0, -.85), (0, -.80), (0, -.75)]
        p += [(i * .05, -.75) for i in range(1, 5)]
        p += [(.20, -.70), (.20, -.65)]
        before = split_segments(p)
        after = split_segments(p, max_length=2.0)
        self.assertEqual(len(before), 5)
        self.assertEqual([(s.start, s.end) for s in after],
                         [(0, 18), (18, 21), (21, 25), (25, 27)])
        self.assertEqual([i for s in after for i in range(s.start, s.end)],
                         list(range(len(p) - 1)))
        self.assertAlmostEqual(sum(s.length for s in before),
                               sum(s.length for s in after))

    def test_extended_total_keeps_independent_straight_limit(self):
        limit = trial_straight_limit(8., 240., extended=True)
        self.assertEqual(limit, 2.)
        p = [(i * .05, 0) for i in range(161)]
        segments = split_segments(p, max_length=limit)
        self.assertEqual(len(segments), 4)
        self.assertTrue(all(s.length <= 2. + 1e-9 for s in segments))
        self.assertAlmostEqual(sum(s.length for s in segments), 8.)
        self.assertEqual([i for s in segments for i in range(s.start, s.end)],
                         list(range(len(p) - 1)))

    def test_extended_mode_is_explicit_and_bounded(self):
        self.assertEqual(trial_straight_limit(1.6, 50.), 1.6)
        for distance, seconds, extended in [(3., 60., False), (2., 61., False),
                (8.1, 240., True), (8., 241., True), (float('nan'), 60., True),
                (2., float('inf'), True), (.1, 60., True)]:
            with self.subTest(distance=distance, seconds=seconds, extended=extended):
                with self.assertRaises(ValueError):
                    trial_straight_limit(distance, seconds, extended)

    def test_prefix_budget_and_degenerate_input(self):
        self.assertEqual(path_prefix([(0, 0), (.3, 0), (.6, 0)], .5), 2)
        self.assertEqual(split_segments([]), [])
        self.assertEqual(split_segments([(0, 0), (0, 0)]), [])
        with self.assertRaises(ValueError):
            split_segments([(math.nan, 0), (0, 1)])
        with self.assertRaises(ValueError):
            split_segments([(0, 0), (0, 1)], max_length=0)


if __name__ == '__main__':
    unittest.main()
