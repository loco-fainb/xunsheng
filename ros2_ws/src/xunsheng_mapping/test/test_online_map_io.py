from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest

import numpy as np

from xunsheng_mapping.online_map_io import save_occupancy_grid
from xunsheng_mapping.compare_maps import load_trinary_map


class TestOnlineMapIO(unittest.TestCase):
    def test_saves_occupancy_states_and_preserves_map_origin(self):
        origin = SimpleNamespace(
            position=SimpleNamespace(x=-1.0, y=2.0),
            orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
        )
        info = SimpleNamespace(width=3, height=2, resolution=0.05, origin=origin)
        message = SimpleNamespace(info=info, data=[0, 100, -1, 25, 65, 0])
        with TemporaryDirectory() as directory:
            path = save_occupancy_grid(message, Path(directory) / 'online')
            metadata, state = load_trinary_map(path)
        # The scorer reads top-left-origin PGM rows, which are vertically
        # flipped relative to the OccupancyGrid data rows.
        np.testing.assert_array_equal(state, [[-1, 1, 0], [0, 1, -1]])
        self.assertEqual(metadata['origin'], [-1.0, 2.0, 0.0])
        self.assertEqual(metadata['resolution'], 0.05)

    def test_rejects_malformed_grid(self):
        info = SimpleNamespace(width=2, height=2, resolution=0.05,
                               origin=SimpleNamespace())
        with self.assertRaises(ValueError):
            save_occupancy_grid(SimpleNamespace(info=info, data=[0, 100]), 'unused')


if __name__ == '__main__':
    unittest.main()
