from pathlib import Path
import unittest

from xunsheng_mapping.frontier_explorer import find_frontiers


class TestFrontiers(unittest.TestCase):
    def test_unknown_ring_yields_safe_adjacent_free_goal(self):
        width = height = 15
        grid = [100] * (width * height)
        for row in range(2, 13):
            for col in range(2, 13):
                grid[row * width + col] = 0
        for row in range(2, 13):
            for col in range(2, 13):
                if row in (2, 12) or col in (2, 12):
                    grid[row * width + col] = -1
        result = find_frontiers(grid, width, height, 0.1, (0.0, 0.0, 0.0),
                                minimum_cells=5, standoff_m=0.15)
        self.assertTrue(result)
        self.assertTrue(all(item.clearance >= 0.15 for item in result))
        self.assertTrue(all(0.0 <= item.x <= 1.5 and 0.0 <= item.y <= 1.5
                            for item in result))

    def test_no_unknown_space_means_mapping_complete(self):
        grid = [0] * (20 * 20)
        self.assertEqual(
            find_frontiers(grid, 20, 20, 0.05, (0.0, 0.0, 0.0)), [],
        )

    def test_small_isolated_unknown_cluster_is_ignored(self):
        width = height = 20
        grid = [100] * (width * height)
        for row in range(4, 16):
            for col in range(4, 16):
                grid[row * width + col] = 0
        grid[10 * width + 10] = -1
        self.assertEqual(
            find_frontiers(grid, width, height, 0.05, (0.0, 0.0, 0.0),
                           minimum_cells=5), [],
        )

    def test_rotated_map_origin_is_respected(self):
        width = height = 12
        grid = [100] * (width * height)
        for row in range(2, 10):
            for col in range(2, 10):
                grid[row * width + col] = 0
        for col in range(2, 10):
            grid[2 * width + col] = -1
        result = find_frontiers(grid, width, height, 0.1, (2.0, 3.0, 1.57079632679),
                                minimum_cells=5, standoff_m=0.15)
        self.assertTrue(result)
        self.assertTrue(all(item.x < 2.8 and item.y > 3.0 for item in result))

    def test_occupancy_grid_row_zero_is_at_map_origin(self):
        width = height = 12
        grid = [100] * (width * height)
        for row in range(3, 9):
            for col in range(3, 9):
                grid[row * width + col] = 0
        for col in range(3, 9):
            grid[2 * width + col] = -1
        result = find_frontiers(grid, width, height, 0.1, (0.0, 0.0, 0.0),
                                minimum_cells=5, standoff_m=0.15)
        self.assertTrue(result)
        self.assertTrue(all(0.25 <= item.y <= 0.45 for item in result))


if __name__ == '__main__':
    unittest.main()
