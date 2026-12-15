"""Unit tests of the pure math helpers (no ROS, no robot). Run: python3 -m unittest test_geometry  (from this folder,
with ../src on PYTHONPATH), or: PYTHONPATH=../src python3 -m unittest discover -s . -p 'test_*.py'"""
import math
import unittest

import numpy as np

from edge_contact_primitives.geometry import closest_points_segments, quat_to_matrix, trapezoid_times


class ClosestPoints(unittest.TestCase):
    def test_skew_interior(self):
        # rod along x at z = 0, pole along z at (x, y) = (1, 1): common perpendicular is along y, length 1
        c1, c2, s, t = closest_points_segments([0, 0, 0], [2, 0, 0], [1, 1, -1], [1, 1, 1])
        np.testing.assert_allclose(c1, [1, 0, 0], atol=1e-12)
        np.testing.assert_allclose(c2, [1, 1, 0], atol=1e-12)
        self.assertAlmostEqual(s, 0.5)
        self.assertAlmostEqual(t, 0.5)

    def test_clamped_to_rod_end(self):
        # the pole is beyond the end of the rod: the closest rod point is its end
        c1, c2, s, t = closest_points_segments([0, 0, 0], [1, 0, 0], [3, 1, -1], [3, 1, 1])
        np.testing.assert_allclose(c1, [1, 0, 0], atol=1e-12)
        np.testing.assert_allclose(c2, [3, 1, 0], atol=1e-12)
        self.assertAlmostEqual(s, 1.0)

    def test_clamped_to_pole_end(self):
        # the rod passes above the top of the pole
        c1, c2, s, t = closest_points_segments([0, 0, 2], [2, 0, 2], [1, 1, 0], [1, 1, 1])
        np.testing.assert_allclose(c2, [1, 1, 1], atol=1e-12)
        self.assertAlmostEqual(t, 1.0)
        self.assertAlmostEqual(np.linalg.norm(c1 - c2), math.sqrt(2.0))

    def test_parallel(self):
        c1, c2, s, t = closest_points_segments([0, 0, 0], [0, 0, 1], [1, 0, 0], [1, 0, 1])
        self.assertAlmostEqual(np.linalg.norm(c1 - c2), 1.0)

    def test_random_against_sampling(self):
        rng = np.random.RandomState(0)
        for _ in range(50):
            p1, q1, p2, q2 = rng.uniform(-1, 1, (4, 3))
            c1, c2, _, _ = closest_points_segments(p1, q1, p2, q2)
            u = np.linspace(0, 1, 201)
            a = p1 + np.outer(u, q1 - p1)
            b = p2 + np.outer(u, q2 - p2)
            brute = np.min(np.linalg.norm(a[:, None, :] - b[None, :, :], axis=2))
            self.assertLessEqual(np.linalg.norm(c1 - c2), brute + 1e-9)
            self.assertLess(np.linalg.norm(c1 - c2), brute + 0.02)


class Rotation(unittest.TestCase):
    def test_z_90(self):
        R = quat_to_matrix([0, 0, math.sin(math.pi / 4), math.cos(math.pi / 4)])
        np.testing.assert_allclose(R @ [1, 0, 0], [0, 1, 0], atol=1e-12)


class Profile(unittest.TestCase):
    def test_trapezoid(self):
        total, v, a = 0.1, 0.005, 0.005
        s = np.linspace(0, total, 51)
        t, T = trapezoid_times(s, total, v, a)
        self.assertEqual(t[0], 0.0)
        self.assertAlmostEqual(t[-1], T)
        self.assertTrue(all(t2 > t1 for t1, t2 in zip(t, t[1:])))
        # cruise phase speed is v: between 20 mm and 80 mm
        i, j = 10, 40
        self.assertAlmostEqual((s[j] - s[i]) / (t[j] - t[i]), v, places=6)

    def test_triangular(self):
        t, T = trapezoid_times([0.0, 0.0005, 0.001], 0.001, 0.005, 0.005)
        self.assertAlmostEqual(T, 2.0 * math.sqrt(0.001 / 0.005), places=9)


if __name__ == "__main__":
    unittest.main()
