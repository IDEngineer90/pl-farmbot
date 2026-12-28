import unittest
import numpy as np
from arm_pick_place import geometry, pose_matches, make_steps, approval_digest, check_approval

class TestPickPlace(unittest.TestCase):
    def test_geometry(self):
        p=[[x,y,500] for x in range(-50,51,5) for y in range(-10,11,5)]
        g=geometry([0,0,0,0,0,0],np.eye(3),[0,0,0],[0,0,0],p,len(p))
        self.assertGreater(g["axis_ratio"],3)
        self.assertAlmostEqual(g["center_base_mm"][2],500)
    def test_bad_depth(self):
        with self.assertRaises(ValueError):
            geometry([0]*6,np.eye(3),[0]*3,[0]*3,[[0,0,500]]*10,100)
    def test_pose_wrap(self):
        self.assertTrue(pose_matches([1,2,3,180,0,0],[1,2,3,-180,0,0]))
        self.assertFalse(pose_matches([1,2,3,0,0,0],[1,2,6,0,0,0]))
    def test_steps(self):
        c={"pregrasp_flange_pose_mm_deg":[100,100,300,180,0,0],"grasp_flange_pose_mm_deg":[100,100,220,180,0,0]}
        p={"preplace_flange_mm_deg":[200,100,300,180,0,0],"place_flange_mm_deg":[200,100,220,180,0,0]}
        stages=make_steps(c,p)
        self.assertEqual([s["action"] for s in stages],["open","move","reobserve","move","close","verify","move","verify","move","move","open","move","verify"])
        p["place_flange_mm_deg"][0]=250
        with self.assertRaises(ValueError): make_steps(c,p)
    def test_approval(self):
        task={"id":"test","index":0,"steps":[{"action":"open"},{"action":"close"}],"expected_pose":[0]*6,"ext_axes":[0]*3,"object":"block"}
        ticket={"digest":approval_digest(task),"issued_at":100}
        check_approval(ticket,task,101)
        with self.assertRaises(ValueError): check_approval(ticket,task,191)
        task["index"]=1
        with self.assertRaises(ValueError): check_approval(ticket,task,101)

if __name__=="__main__": unittest.main()
