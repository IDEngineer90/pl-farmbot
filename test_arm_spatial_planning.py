import unittest
import numpy as np
from arm_spatial_planning import transform, grasp_candidates

class SpatialTests(unittest.TestCase):
    def test_offset(self):
        r = transform([100,0,0,0,0,0], np.eye(3), [0,0,0], [0,0,10],
                      [[0,0,100],[10,0,100],[20,0,100]])
        np.testing.assert_allclose(r["relative_tcp_flange_axes_mm"], [10,0,90])
        np.testing.assert_allclose(r["center_base_mm"], [110,0,100])
    def test_candidates_never_approved(self):
        r = grasp_candidates([100,100,100], [1,0,0], [0,0,10], 80, 5)
        self.assertEqual(len(r),2)
        self.assertFalse(r[0]["execution_allowed"])
        self.assertAlmostEqual(r[0]["pregrasp_flange_pose_mm_deg"][2],190)
    def test_ambiguous(self):
        with self.assertRaises(ValueError):
            grasp_candidates([0,0,0],[1,0,0],[0,0,0],80,1)

if __name__ == "__main__":
    unittest.main()
