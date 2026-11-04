import importlib.util
from pathlib import Path
import unittest

import numpy as np

spec = importlib.util.spec_from_file_location(
    'estimate_table', Path(__file__).resolve().parents[1] / 'scripts' / 'estimate_table.py')
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


class TableTests(unittest.TestCase):
    def cloud(self, height=-.25):
        x, y = np.meshgrid(np.linspace(-.2, .2, 81), np.linspace(-.2, .2, 81))
        return np.column_stack((x.ravel(), y.ravel(), np.full(x.size, height)))

    def estimate(self, points, mask=None, up=(0, 0, 1), **kwargs):
        if mask is None:
            mask = np.ones(len(points), dtype=bool)
        return module.estimate_table(points, mask, up, footprint_radius=.025,
                                     object_height=.1, **kwargs)

    def test_table_below_arm_base_is_valid(self):
        result = self.estimate(self.cloud())
        self.assertAlmostEqual(result['height_along_up_m'], -.25)
        self.assertFalse(result['execution_ready'])
        self.assertGreater(len(result['candidate_centers_base_m']), 0)

    def test_rotated_base_uses_gravity_not_base_z(self):
        points = self.cloud()
        angle = np.deg2rad(25)
        rotation = np.array([[1, 0, 0], [0, np.cos(angle), -np.sin(angle)],
                             [0, np.sin(angle), np.cos(angle)]])
        result = self.estimate(points @ rotation.T, up=rotation[:, 2])
        self.assertAlmostEqual(result['height_along_up_m'], -.25, places=6)
        np.testing.assert_allclose(result['plane']['normal'], rotation[:, 2], atol=1e-6)

    def test_hole_remains_blocked(self):
        points = self.cloud()
        points = points[np.linalg.norm(points[:, :2], axis=1) > .06]
        result = self.estimate(points)
        candidates = np.asarray(result['candidate_centers_base_m'])
        self.assertGreater(len(candidates), 0)
        self.assertTrue((np.linalg.norm(candidates[:, :2], axis=1) > .06).all())

    def test_obstacle_outside_table_mask_blocks_footprint(self):
        table = self.cloud()
        obstacles = table[(np.abs(table[:, 0]) < .03) & (np.abs(table[:, 1]) < .03)].copy()
        obstacles[:, 2] += .04
        points = np.vstack((table, obstacles))
        mask = np.arange(len(points)) < len(table)
        result = self.estimate(points, mask)
        candidates = np.asarray(result['candidate_centers_base_m'])
        self.assertGreater(len(candidates), 0)
        self.assertFalse(((np.abs(candidates[:, 0]) < .05) &
                          (np.abs(candidates[:, 1]) < .05)).any())

    def test_tiny_surface_has_no_supported_candidate(self):
        points = self.cloud()
        points[:, :2] *= .1
        result = self.estimate(points)
        self.assertEqual(result['status'], 'no_supported_candidate')
        self.assertEqual(result['candidate_centers_base_m'], [])

    def test_vertical_surface_is_rejected(self):
        points = self.cloud()[:, [2, 1, 0]]
        with self.assertRaises(ValueError): self.estimate(points)

    def test_line_is_rejected(self):
        points = np.column_stack((np.linspace(0, 1, 100), np.zeros((100, 2))))
        with self.assertRaises(ValueError): self.estimate(points)

    def test_nonfinite_points_do_not_poison_plane(self):
        points = np.vstack((self.cloud(), [np.nan, 0, 0], [0, np.inf, 0]))
        result = self.estimate(points)
        self.assertTrue(np.isfinite(result['height_along_up_m']))

    def test_sparse_depth_does_not_fill_unknown_space(self):
        points = self.cloud()[::15]
        result = self.estimate(points)
        self.assertEqual(result['candidate_centers_base_m'], [])

    def test_invalid_inputs(self):
        for up in ((0, 0, 0), (np.nan, 0, 1)):
            with self.assertRaises(ValueError): self.estimate(self.cloud(), up=up)
        with self.assertRaises(ValueError):
            self.estimate(self.cloud(), mask=np.ones(len(self.cloud()), dtype=int))
        with self.assertRaises(ValueError): self.estimate(self.cloud(), cell_size=0)


if __name__ == '__main__':
    unittest.main()
