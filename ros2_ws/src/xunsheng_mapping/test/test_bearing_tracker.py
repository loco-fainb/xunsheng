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


if __name__ == '__main__':
    unittest.main()
