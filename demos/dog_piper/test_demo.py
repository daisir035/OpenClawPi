"""Timeline contract checks, independent of external model files."""
import unittest
import numpy as np
from demo import sample, DURATION, PROFILES, dog_mode


class TimelineTests(unittest.TestCase):
    def setUp(self):
        self.down = {'test_leg': 1.5}
        self.up = {'test_leg': 0.5}

    def test_distinct_absolute_side_targets(self):
        for t, degree, leg in [(0, 0, 1.5), (3, 0, 1.5), (7, -90, 1.5),
                               (15, 0, 0.5), (19, 90, 0.5), (22, 0, 0.5)]:
            q, _ = sample(t, self.down, self.up)
            self.assertAlmostEqual(np.rad2deg(q['piper_joint1']), degree)
            self.assertAlmostEqual(q['test_leg'], leg)

    def test_timeline_clamps_and_rejects_nonfinite_time(self):
        self.assertEqual(sample(-10, self.down, self.up), sample(0, self.down, self.up))
        self.assertEqual(sample(100, self.down, self.up), sample(DURATION, self.down, self.up))
        for t in (float('nan'), float('inf')):
            with self.assertRaises(ValueError):
                sample(t, self.down, self.up)

    def test_profiles_and_body_modes(self):
        for t, profile in [(7, 'grab'), (19, 'place')]:
            q, _ = sample(t, self.down, self.up)
            for name, degree in zip(PROFILES['joint_names'], PROFILES[profile]['joint_degrees']):
                self.assertAlmostEqual(np.rad2deg(q[name]), degree)
        self.assertIn('阻尼趴卧', dog_mode(7))
        self.assertIn('退出阻尼', dog_mode(12))
        self.assertEqual(dog_mode(19), '站立位置保持')
        self.assertFalse(PROFILES['execution_ready'])

    def test_stage_transitions_are_continuous(self):
        for t in (2, 4, 6, 8, 10, 14, 16, 18, 20):
            before, _ = sample(t - 1e-5, self.down, self.up)
            after, _ = sample(t + 1e-5, self.down, self.up)
            self.assertTrue(all(abs(before[k] - after[k]) < 1e-7 for k in before))


if __name__ == '__main__':
    unittest.main()
