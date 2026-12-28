import unittest
import numpy as np
from metric_motion import clearance

class ClearanceTests(unittest.TestCase):
    def sample(self, value=2000):
        return np.full((480,640),value,dtype=np.uint16)
    def test_fresh_clear(self):
        r=clearance([(self.sample(),.001,10)],10.1,.85,True)
        self.assertTrue(r["safe"])
        self.assertAlmostEqual(r["safe_distance_m"],.5)
        self.assertAlmostEqual(r["wall_depth_m"],2)
    def test_unknown_mount(self):
        self.assertFalse(clearance([(self.sample(),.001,10)],10.1,.85,False)["safe"])
    def test_missing_stale_invalid(self):
        for frames in [[],[(None,.001,10)],[(self.sample(),.001,9)],[(self.sample(0),.001,10)]]:
            self.assertFalse(clearance(frames,10.1,.85,True)["safe"])
    def test_obstacle_and_missing_second_camera(self):
        d=self.sample()
        d[240,320]=500
        self.assertFalse(clearance([(d,.001,10)],10.1,.85,True)["safe"])
        self.assertFalse(clearance([(self.sample(),.001,10),(None,.001,10)],10.1,.85,True)["safe"])

if __name__=="__main__": unittest.main()
