"""No actuator access: simulated RTK/depth and reviewed survey grid."""
import math
import time
import unittest
import tempfile
from pathlib import Path

import numpy as np

from mission_tracker import MissionTracker
from robot_navigation import cell, free
from rtk_mission import Policy, RtkMission, angle
from rtk_detours import Detour, gps, enu, project
from test_rtk_mission import config, fix, depth, wp, LAT, LON


def detour_config(now, **changes):
    c=config(now)
    c.update(allow_turns=True,turn_swept_area_verified=True,clearance_m=2.5,
             max_distance_m=30,max_duration_s=300,valid_until=now+600,
             stopping_margin_m=.25,speed_mps=.25)
    c["detour"]={
        "enabled":True,"survey_verified":True,"gnss_base_reference_verified":True,
        "camera_projection_verified":True,"controlled_area_verified":True,
        "camera_serial":"SIM","reviewed_at":now-1,
        "footprint_radius_m":.35,"height_m":1.5,"floor_tolerance_m":.04,
        "projection_error_m":.05,"static_projection_error_m":.05,"max_turn_rate_deg_s":30,"max_extra_distance_m":10,"max_detour_s":150,
        "max_attempts":3,
        "R_body_camera":[[0,0,1],[-1,0,0],[0,-1,0]],
        "t_body_camera_m":[0,0,.7],
        "survey":{"verified":True,"frame":"rtk_enu","gnss_origin":[LAT,LON],
                  "map_id":"SIM","timestamp":now-5,"resolution_m":.2,
                  "origin_m":[-8,-8],"cells":[[0]*80 for _ in range(80)]}}
    c["detour"].update(changes)
    return c


def point_fix(now,xy,heading=0,epoch="a",**kw):
    a,b=gps((LAT,LON),xy)
    return fix(now,epoch=epoch,heading=heading,lat=a,lon=b,**kw)


def observation(now, pts=(), blocked=False, **kw):
    d=depth(now,clearance_m=2.5,detour_points=np.asarray(pts,dtype=float).reshape(-1,2))
    for z in d["zones"].values():
        z["distance_m"]=4
    if blocked:
        d["state"]="blocked"
        d["zones"]["center"].update(state="blocked",distance_m=2)
    return d|kw


class DetourTests(unittest.TestCase):
    def setUp(self):
        self.now=time.time()
        self.tmp=tempfile.TemporaryDirectory()
        root=Path(self.tmp.name)
        (root/"mission.json").write_text('{"mission":[]}')
        self.tr=MissionTracker(root/"mission.json",root/"state.json")
        self.tr.create([wp(5)])
        self.tr.start()
    def tearDown(self):
        self.tmp.cleanup()
    def begin(self,cfg=None):
        self.p=Policy.from_dict(cfg or detour_config(self.now),self.now)
        c=RtkMission(self.tr.progress(),self.p,point_fix(self.now,(0,0)),
                     observation(self.now),self.now,0)
        self.tr.start_current()
        return c
    def tick(self,c,t,xy=(0,0),heading=0,pts=(),blocked=False,**kw):
        w=self.now+t
        return c.tick(self.tr.progress(),point_fix(w,xy,heading,str(t)),
                      observation(w,pts,blocked,**kw),w,t)
    def test_detect_and_plan_at_2_8_m_before_sector_stop_threshold(self):
        c=self.begin()
        self.assertEqual(self.tick(c,.1)["code"],"F")
        w=self.now+.2
        d=observation(w,[(2.8,0)],False)
        d["zones"]["center"]["distance_m"]=2.8
        r=c.tick(self.tr.progress(),point_fix(w,(0,0),epoch="early"),d,w,.2)
        self.assertEqual(r["code"],"S")
        self.assertEqual(c.status()["events"][-1]["kind"],"detour_stop_and_plan")
        self.assertEqual(c.status()["events"][-1]["depth"]["distances_m"]["center"],2.8)
        r=self.tick(c,.8,pts=[(2.8,0)])
        self.assertNotEqual(r["state"],"HOLD",r)
        self.assertEqual(c.status()["events"][-1]["kind"],"detour_plan_ready")

    def test_blocked_stop_before_plan_then_turn(self):
        c=self.begin()
        self.assertEqual(self.tick(c,.1)["code"],"F")
        self.assertEqual(self.tick(c,.2,pts=[(2,0)],blocked=True)["code"],"S")
        self.assertTrue(c.detour.active)
        self.assertEqual(self.tick(c,.4,pts=[(2,0)],blocked=True)["code"],"S")
        result=self.tick(c,.75,pts=[(2,0)],blocked=True)
        self.assertIn(result["code"],("L","R"),result)
        self.assertEqual(self.tr.progress()["done_count"],0)
        self.assertGreater(c.detour.planned_length_m,5)
        self.assertFalse(c.detour.segment((0,0),(0,5)))
        self.assertEqual(c.detour.run_attempts,1)
    def test_detour_full_closed_loop_simulation_and_rejoin(self):
        c=self.begin()
        xy=np.array([0.,0.]); bearing=0.; codes=set()
        obstacle=np.array([0.,2.0])
        saw_detour=False
        arrival=None
        for i in range(1,2000):
            t=i*.1
            delta=obstacle-xy
            h=math.radians(bearing)
            body=(delta[0]*math.sin(h)+delta[1]*math.cos(h),
                  -delta[0]*math.cos(h)+delta[1]*math.sin(h))
            visible=body[0]>.1 and abs(body[1])<=body[0]*.65 and math.hypot(*body)<=5
            blocked=visible and body[0]<=2.5
            r=self.tick(c,t,tuple(xy),bearing,pts=[body] if visible else [],blocked=blocked)
            codes.add(r["code"])
            saw_detour |= c.detour.active
            if r["state"]=="ARRIVED":
                arrival=r;break
            self.assertNotEqual(r["state"],"HOLD",(t,xy,bearing,r,c.detour.status()))
            if r["code"]=="F":
                xy+=np.array([math.sin(h),math.cos(h)])*.025
                self.assertTrue(free(c.detour.safe(),cell(c.detour.map,xy.tolist())))
            elif r["code"]=="R":
                bearing=(bearing+3)%360
            elif r["code"]=="L":
                bearing=(bearing-3)%360
            self.assertEqual(self.tr.progress()["done_count"],0)
        self.assertIsNotNone(arrival,c.status())
        self.assertTrue(saw_detour)
        self.assertGreaterEqual(c.detour.rejoined,1)
        self.assertIn("F",codes)
        self.assertTrue({"L","R"}&codes)
        self.assertEqual(arrival["arrival"]["fix_count"],3)
        self.assertLessEqual(math.dist(xy,(0,5)),.25)
    def test_planner_selects_either_side_based_on_survey(self):
        for forbidden_east in (True,False):
            cfg=detour_config(self.now)
            grid=cfg["detour"]["survey"]["cells"]
            for y in range(35,64):
                for x in (range(48,80) if forbidden_east else range(0,32)):
                    grid[y][x]=-1
            p=Policy.from_dict(cfg,self.now)
            nav=Detour(p,self.now)
            d=observation(self.now,[(2,0)],True)
            nav.observe((LAT,LON),0,point_fix(self.now,(0,0)),d,self.now)
            goal=gps(p.origin,(0,5))
            self.assertIsNone(nav.next(p.origin,goal,d,0,0,0))
            target=nav.next(p.origin,goal,d,.6,0,0)
            e,n=enu(p.origin,target)
            self.assertLess(e,0) if forbidden_east else self.assertGreater(e,0)

    def test_replan_stops_when_new_obstacle_blocks_detour(self):
        c=self.begin()
        self.tick(c,.1,pts=[(2,0)],blocked=True)
        r=self.tick(c,.7,pts=[(2,0)],blocked=True)
        self.assertIn(r["code"],("L","R"))
        # Add a new obstacle at the first local target. It must be outside
        # the current inflated footprint to permit a replan rather than HOLD.
        first=c.detour.path[0]
        pts=[(2,0),(first[1],-first[0])]
        r=self.tick(c,.8,pts=pts,blocked=True)
        self.assertEqual(r["code"],"S")
        self.assertTrue(r["state"]=="HOLD" or c.detour.pending is not None)
        self.assertEqual(self.tr.progress()["done_count"],0)

    def test_timing_error_budget_veto(self):
        c=self.begin()
        w=self.now+.2
        f=point_fix(w,(0,0),epoch="b",heading_ts=w-.05)
        r=c.tick(self.tr.progress(),f,observation(w),w,.2)
        self.assertEqual(r["reason"],"DETOUR_PROJECTION_TIMING_ERROR_EXCEEDS_BUDGET")

    def test_no_path_unknown_cells(self):
        cfg=detour_config(self.now)
        survey=cfg["detour"]["survey"]
        # Wall of unknown cells across the surveyed area.
        survey["cells"][50]=[-1]*80
        c=self.begin(cfg)
        self.assertEqual(self.tick(c,.1)["code"],"S")
        r=self.tick(c,.7)
        self.assertEqual(r["state"],"HOLD",r)
        self.assertIn("no conservatively free path",r["reason"])
    def test_unknown_coverage_veto(self):
        c=self.begin()
        bad=observation(self.now+.1,[(2,0)],True)
        bad["zones"]["left"]["valid_fraction"]=.1
        r=c.tick(self.tr.progress(),point_fix(self.now+.1,(0,0),epoch="b"),bad,self.now+.1,.1)
        self.assertEqual(r["state"],"HOLD")
        self.assertEqual(r["reason"],"DETOUR_DEPTH_COVERAGE_INSUFFICIENT")
    def test_stale_or_unsynchronized_depth(self):
        c=self.begin()
        r=self.tick(c,.5,frame_timestamp=self.now)
        self.assertEqual(r["reason"],"DETOUR_DEPTH_UNKNOWN_OR_STALE")
    def test_emergency_distance_veto(self):
        c=self.begin()
        d=observation(self.now+.1,[(.2,0)],True)
        d["zones"]["center"]["distance_m"]=.2
        r=c.tick(self.tr.progress(),point_fix(self.now+.1,(0,0),epoch="b"),d,self.now+.1,.1)
        self.assertEqual(r["reason"],"DETOUR_EMERGENCY_CLEARANCE")
    def test_obstacle_too_close_for_rotation(self):
        c=self.begin()
        r=self.tick(c,.1,pts=[(.6,0)],blocked=True)
        self.assertEqual(r["reason"],"DETOUR_CURRENT_SWEEP_NOT_FREE")
    def test_explicit_turn_and_survey_review_required(self):
        for flag in ("survey_verified","camera_projection_verified","controlled_area_verified"):
            with self.subTest(flag=flag):
                cfg=detour_config(self.now,**{flag:False})
                with self.assertRaises(ValueError):
                    Policy.from_dict(cfg,self.now)
        cfg=detour_config(self.now);cfg["allow_turns"]=False
        with self.assertRaises(ValueError):
            Policy.from_dict(cfg,self.now)
    def test_obstacle_persists_no_fill_unknown(self):
        c=self.begin()
        self.tick(c,.1,pts=[(2,0)],blocked=True)
        count=c.detour.obstacles
        self.tick(c,.2,pts=[])
        self.assertEqual(c.detour.obstacles,count)
        self.assertFalse(c.detour.segment((0,0),(0,5)))
    def test_distance_limit_rejects_detour(self):
        c=self.begin(detour_config(self.now,max_extra_distance_m=.5))
        self.tick(c,.1,pts=[(2,0)],blocked=True)
        r=self.tick(c,.7,pts=[(2,0)],blocked=True)
        self.assertEqual(r["reason"],"DETOUR_EXTRA_DISTANCE_EXCEEDED")
    def test_map_alignment_rotates_and_preserves_unknown(self):
        from rtk_detour_survey import align
        source={"verified":True,"timestamp":self.now,"map_id":"source",
                "resolution_m":.2,"origin_m":[-4,-4],"cells":[[0]*40 for _ in range(40)]}
        source["cells"][20][30]=1
        source["cells"][30][20]=-1
        # Source east maps to RTK north, source north to RTK west.
        def anchor(x,y):
            return {"map_xy_m":[x,y],"rtk_lat_lon":list(gps((LAT,LON),(-y,x)))}
        result=align(source,[LAT,LON],[anchor(0,0),anchor(3,0),anchor(0,3)],self.now)
        grid=np.asarray(result["cells"])
        x,y=cell(result,(-.1,2.1))
        self.assertEqual(grid[y,x],1)
        x,y=cell(result,(-2.1,.1))
        self.assertEqual(grid[y,x],-1)
        x,y=cell(result,(1,1))
        self.assertEqual(grid[y,x],0)
        with self.assertRaises(ValueError):
            align(source,[LAT,LON],[anchor(0,0),anchor(3,0),anchor(4,0)],self.now)

    def test_geometry_projection_and_serial(self):
        raw=np.zeros((480,640),dtype=np.uint16)
        raw[240,320]=2000
        cfg=detour_config(self.now)["detour"]
        p=project(raw,(400,400,320,240),cfg,.001,"SIM")
        self.assertAlmostEqual(p[0][0],2)
        self.assertAlmostEqual(p[0][1],0)
        with self.assertRaises(ValueError):
            project(raw,(400,400,320,240),cfg,.001,"WRONG")


if __name__=="__main__":
    unittest.main()
