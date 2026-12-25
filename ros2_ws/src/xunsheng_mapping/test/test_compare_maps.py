from pathlib import Path
import tempfile
import unittest

from xunsheng_mapping.compare_maps import compare_maps


def write_map(folder, name, rows):
    height, width = len(rows), len(rows[0])
    raster = bytes(value for row in rows for value in row)
    image = folder / f'{name}.pgm'
    image.write_bytes(f'P5\n{width} {height}\n255\n'.encode() + raster)
    yaml_path = folder / f'{name}.yaml'
    yaml_path.write_text(
        f'image: {name}.pgm\nmode: trinary\nresolution: 1.0\n'
        'origin: [0.0, 0.0, 0.0]\nnegate: 0\n'
        'occupied_thresh: 0.65\nfree_thresh: 0.196\n',
        encoding='utf-8',
    )
    return yaml_path


class TestMapComparison(unittest.TestCase):
    def test_identical_maps_have_perfect_similarity(self):
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)
            rows = [[0, 0, 0, 0], [0, 255, 255, 0],
                    [0, 255, 0, 0], [0, 0, 0, 0]]
            reference = write_map(folder, 'reference', rows)
            online = write_map(folder, 'online', rows)
            report = compare_maps(reference, online, (0.0, 0.0, 0.0))
            self.assertAlmostEqual(report['occupied_iou'], 1.0)
            self.assertAlmostEqual(report['free_iou'], 1.0)
            self.assertAlmostEqual(report['known_space_coverage'], 1.0)

    def test_unknown_online_cells_reduce_coverage(self):
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)
            reference = write_map(folder, 'reference', [[0] * 4 for _ in range(4)])
            online_rows = [[0] * 4 for _ in range(4)]
            online_rows[0][0] = 205
            online = write_map(folder, 'online', online_rows)
            report = compare_maps(reference, online, (0.0, 0.0, 0.0))
            self.assertAlmostEqual(report['known_space_coverage'], 15 / 16)

    def test_start_pose_alignment_is_offline_and_rigid(self):
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)
            rows = [[0, 0, 0], [0, 255, 0], [0, 0, 0]]
            reference = write_map(folder, 'reference', rows)
            online = write_map(folder, 'online', rows)
            report = compare_maps(reference, online, (3.0, -2.0, 1.57079632679))
            self.assertEqual(report['offline_alignment_initial_pose'],
                             [3.0, -2.0, 1.57079632679])


if __name__ == '__main__':
    unittest.main()
