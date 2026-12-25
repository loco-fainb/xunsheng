import math
import unittest

from xunsheng_mapping.bearing_tracker import BearingTracker


class TestBearingTracker(unittest.TestCase):
    def test_intersects_positive_bearings_from_separated_poses(self):
        target = (4.0, 3.0)
        tracker = BearingTracker()
        for x, y in [(0.0, 0.0), (2.0, 0.2), (2.3, 1.0), (1.0, 2.0)]:
            tracker.add(x, y, math.atan2(target[1] - y, target[0] - x), 0.9, 1.0)
        estimate = tracker.estimate(now=1.0)
        self.assertIsNotNone(estimate)
        self.assertAlmostEqual(estimate.x, target[0], places=6)
        self.assertAlmostEqual(estimate.y, target[1], places=6)
        self.assertGreaterEqual(estimate.inliers, 3)

    def test_rejects_parallel_bearings_without_baseline(self):
        tracker = BearingTracker()
        for x in (0.0, 0.1, 0.2, 0.3):
            tracker.add(x, 0.0, 0.1, 0.8, 1.0)
        self.assertIsNone(tracker.estimate(now=1.0))

    def test_multiple_peaks_cannot_turn_two_windows_into_three_inliers(self):
        tracker = BearingTracker()
        for observation_id, x in enumerate([0.0, 2.0]):
            for offset in (0.0, 0.02, 0.04):
                tracker.add(x, 0.0, math.atan2(3.0, 1.0 - x) + offset,
                            observation_id=observation_id)
        self.assertIsNone(tracker.estimate())

    def test_backward_ray_cannot_supply_a_missing_baseline(self):
        tracker = BearingTracker()
        for _ in range(3):
            tracker.add(0.0, 0.0, 0.0)
        tracker.add(2.0, 1.0, math.pi / 2)
        self.assertIsNone(tracker.estimate())

    def test_discards_stale_evidence(self):
        tracker = BearingTracker()
        for x, y in [(0.0, 0.0), (2.0, 0.0), (1.0, 2.0)]:
            tracker.add(x, y, math.atan2(3.0 - y, 4.0 - x), 1.0, 1.0)
        self.assertIsNone(tracker.estimate(now=100.0))

    def test_coherent_single_view_direction_is_available_for_frontier_bias(self):
        tracker = BearingTracker()
        tracker.add(0.0, 0.0, 0.4, 0.8, 2.0)
        tracker.add(0.2, 0.1, 0.45, 0.8, 2.2)
        self.assertAlmostEqual(tracker.direction(now=2.2), 0.425, delta=0.03)

    def test_weighted_multi_peak_history_prefers_consistent_direct_bearing(self):
        target = (4.0, 3.0)
        tracker = BearingTracker()
        for observation_id, (x, y) in enumerate(
                [(0.0, 0.0), (2.0, 0.2), (2.3, 1.0), (1.0, 2.0)]):
            angle = math.atan2(target[1] - y, target[0] - x)
            tracker.add(x, y, angle, 0.95, 1.0, observation_id)
            tracker.add(x, y, angle + 0.9, 0.45, 1.0, observation_id)
        estimate = tracker.estimate(now=1.0)
        self.assertIsNotNone(estimate)
        self.assertAlmostEqual(estimate.x, target[0], places=6)
        self.assertAlmostEqual(estimate.y, target[1], places=6)
        self.assertEqual(estimate.primary_inliers, 4)

    def test_primary_peak_consensus_beats_larger_reflection_consensus(self):
        target = (4.0, 3.0)
        reflection_target = (1.2, -0.5)
        poses = [(0.0, 0.0), (1.1, 0.2), (2.2, 0.5), (0.5, 1.8),
                 (2.8, 1.6), (1.0, 2.7), (3.0, -0.4), (0.0, 3.0),
                 (2.5, 3.0), (3.0, 1.0), (1.5, -1.0), (0.0, 1.5)]
        tracker = BearingTracker()
        for observation_id, (x, y) in enumerate(poses):
            target_angle = math.atan2(target[1] - y, target[0] - x)
            tracker.add(x, y, target_angle, 0.8, 1.0, observation_id,
                        primary=observation_id < 5)
            if observation_id >= 5:
                reflection_angle = math.atan2(
                    reflection_target[1] - y, reflection_target[0] - x
                )
                tracker.add(x, y, reflection_angle, 0.65, 1.0, observation_id,
                            primary=False)
        estimate = tracker.estimate(now=1.0, inlier_tolerance=0.20, min_inliers=4)
        self.assertIsNotNone(estimate)
        self.assertGreaterEqual(estimate.primary_inliers, 4)
        self.assertAlmostEqual(estimate.x, target[0], places=5)
        self.assertAlmostEqual(estimate.y, target[1], places=5)


if __name__ == '__main__':
    unittest.main()
