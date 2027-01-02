"""Pure localization decision tests: no live sensor or controller switch."""
import unittest
from localization_switch import LocalizationSelector
from test_rtk_mission import fix

class SwitchTests(unittest.TestCase):
    def setUp(self):
        self.s=LocalizationSelector([4])
        self.base=1000.
        self.label="outdoor"
        self.goal_frame="gps"
        self.goal_map_id=None
        self.stopped_since=self.base
    def observe(self, t, **kw):
        now=self.base+t
        map_id="garage"
        grid=dict(verified=True,map_id=map_id,timestamp=now,resolution_m=.1,
                  origin_m=[0,0],cells=[[0]*20 for _ in range(20)])
        pose=dict(verified=True,source="rtabmap",map_id=map_id,timestamp=now,
                  x_m=1,y_m=1,yaw_deg=0,position_error_m=.05)
        defaults=dict(now=now,gnss=fix(now,epoch=str(t)),grid=grid,pose=pose,
            map_config=dict(verified=True,max_pose_error_m=.1,footprint_radius_m=.3),
            scene=dict(scene=self.label,capture_id="capture",capture_timestamp=self.base),
            stationary_confirmed=True,stopped_since=self.stopped_since,
            goal_frame=self.goal_frame,goal_map_id=self.goal_map_id)
        return self.s.observe(**(defaults|kw))
    def test_stable_outdoor_gps(self):
        for t in (0,.5):
            self.assertEqual(self.observe(t)["recommended_mode"],"hold")
        r=self.observe(1)
        self.assertEqual(r["recommended_mode"],"rtk")
        self.assertTrue(r["handoff_required"])
        self.assertFalse(r["motion_authorized"])
    def test_indoor_even_good_gps(self):
        self.label="indoor"
        self.goal_frame="map";self.goal_map_id="garage"
        for t in (0,.5,1):
            r=self.observe(t)
        self.assertEqual(r["recommended_mode"],"rtabmap")
        self.assertTrue(r["rtk_valid"])
        self.assertFalse(r["motion_authorized"])
    def test_gps_goal_cannot_be_silently_transformed(self):
        self.label="indoor"
        r=self.observe(0)
        self.assertEqual(r["recommended_mode"],"hold")
        self.assertTrue(r["rtabmap_valid"])
        self.assertFalse(r["rtabmap_goal_compatible"])
    def test_outdoor_bad_gps_mapped_target(self):
        self.goal_frame="map";self.goal_map_id="garage"
        for t in (0,.5,1):
            r=self.observe(t,gnss=fix(self.base+t,epoch=str(t),fix_quality=5))
        self.assertEqual(r["recommended_mode"],"rtabmap")
    def test_unknown_scene_and_transition(self):
        for scene in ("unknown","transition"):
            self.label=scene
            self.assertEqual(self.observe(0)["candidate"],"hold")
    def test_stale_camera_and_fake_clock(self):
        for stamp in (999,1001,float("nan")):
            r=self.observe(0,scene=dict(scene="outdoor",capture_timestamp=stamp,capture_id="id"))
            self.assertEqual(r["recommended_mode"],"hold")
    def test_repeated_epoch_not_counted(self):
        for t in (0,.5,1,1.5):
            r=self.observe(t,gnss=fix(self.base+t,epoch="same"))
        self.assertEqual(r["stable_samples"],1)
        self.assertEqual(r["recommended_mode"],"hold")
    def test_lost_quality_resets_hysteresis(self):
        self.observe(0);self.observe(.5)
        self.assertEqual(self.observe(.8,gnss=fix(self.base+.8,fix_quality=5))["candidate"],"hold")
        self.assertEqual(self.observe(1)["stable_samples"],1)
    def test_moving_does_not_switch(self):
        r=self.observe(0,stationary_confirmed=False,current_mode="rtk")
        self.assertEqual(r["recommended_mode"],"rtk")
        r=self.observe(.1,stationary_confirmed=False,current_mode="rtk",gnss=None)
        self.assertEqual(r["recommended_mode"],"hold")
        self.assertFalse(r["motion_authorized"])
    def test_invalid_map(self):
        self.label="indoor";self.goal_frame="map";self.goal_map_id="garage"
        r=self.observe(0,pose=dict(verified=True,source="gnss_vo"))
        self.assertFalse(r["rtabmap_valid"])
        self.assertEqual(r["recommended_mode"],"hold")
