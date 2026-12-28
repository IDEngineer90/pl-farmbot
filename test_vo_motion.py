import math
import unittest
import numpy as np
from vo_motion import rigid_motion_3d, yaw_from_R


class TestVo(unittest.TestCase):
    def test_recovers_known_transform(self):
        rng = np.random.default_rng(0)
        P = rng.uniform(-1, 1, (40, 3))
        a = 0.3
        Rz = np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]])
        t = np.array([0.5, -0.2, 0.1])
        Q = P @ Rz.T + t + rng.normal(0, 1e-4, (40, 3))
        R, t2, rms = rigid_motion_3d(P, Q)
        self.assertTrue(np.allclose(R, Rz, atol=1e-3))
        self.assertTrue(np.allclose(t2, t, atol=1e-3))
        self.assertLess(rms, 1e-3)
        self.assertAlmostEqual(yaw_from_R(R), a, delta=1e-3)

    def test_degenerate_raises(self):
        with self.assertRaises(ValueError):
            rigid_motion_3d([[0, 0, 0], [1, 0, 0], [2, 0, 0]], [[0, 0, 0], [1, 0, 0], [2, 0, 0]])


if __name__ == "__main__":
    unittest.main()
