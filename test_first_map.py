"""No serial, RealSense, RTAB-Map binary or ARrobots dependency."""
import importlib.util
import json
import os
from pathlib import Path
import sys
import tempfile
import threading
import time
from types import ModuleType, SimpleNamespace
import unittest
from unittest.mock import patch

import robot_navigation as nav
from mapping import first_map as fm
from mapping.frame_feed import native_clear
from phase4_bridge import MotionWindow
from robot_trajectory import fingerprint

SID, CAM, RUN = "a" * 32, "b" * 32, "c" * 32
PROJECT = Path(__file__).resolve().parent


def load_module(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


class FirstMapTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.now = time.time()
        for p in (patch.dict(os.environ, ROVER_PROJECT_DIR=tmp.name, ROVER_RUNTIME_DIR=tmp.name,
                             ROVER_MAPPING_RUNTIME=tmp.name, ROVER_FIRST_MAP_LIVE="1",
                             ROVER_PHASE4_LIVE="0"),
                  ):
            p.start()
            self.addCleanup(p.stop)
        self.env = dict(
            verified=True, allow_live_dispatch=False, allow_first_map_survey=True,
            reviewed_by="fixture", expires_utc="2099-01-01T00:00:00Z",
            source="rtabmap", map_id="warehouse", max_speed_mps=.2,
            drive_speed_mps=.2, max_distance_m=3, max_duration_s=10,
            turn_rate_radps=.5, min_soc_percent=20, max_pose_age_s=.5,
            precision=True, stopping_margin_m=.3,
            park_joints=[0]*6, park_ext_axes=[0]*3,
            geofence_m={"min": [-5, -5], "max": [5, 5]},
            first_map_clearance_m=1.2, first_map_settle_s=.25,
            first_map_max_steps=2, first_map_max_rotation_deg=180,
        )
        self.loc = dict(
            verified=False, source="rtabmap", adapter="native", map_id="warehouse",
            position_error_m=.05, camera_serial="fixture",
            R_body_camera=[[0,0,1],[-1,0,0],[0,-1,0]], t_body_camera_m=[0,0,.7],
            sweep=dict(verified=True, front_m=.6, rear_m=.6, half_width_m=.5,
                       height_m=1.5, margin_m=.5, floor_tolerance_m=.02),
        )
        self.nc = dict(verified=False, footprint_radius_m=.8, max_pose_error_m=.1)
        for name, d in zip(fm.CONFIGS, (self.env, self.loc, self.nc)):
            self.save(name,d)
        self.lease = {"owner":"test", "token":"fixture", "acquired_at":self.now}
        self.save("control", self.lease)
        self.save("battery_state",dict(last_reading_ts=self.now,soc_percent=80))
        self.files = fm.config(self.root,self.now)
        self.active = dict(run_id=RUN, epoch="epoch", native_session=SID,
                           camera_session=CAM, map_id="warehouse",
                           configs=fm.signature(self.files), lease_digest=fingerprint(self.lease),
                           distance_start=0, rotation_start=0, expires_at=self.now+10)
        self.save("first_map_active",self.active)
        self.pose = dict(verified=False, tracking_ok=True, tracking=True,
                         mode="new", source="rtabmap", map_id="warehouse",
                         native_session=SID,camera_session=CAM,sequence=1,
                         x_m=0.,y_m=0.,yaw_deg=0.,
                         position_error_m=.05,distance_travelled_m=0.,rotation_travelled_deg=0.)
        self.data = dict(verified=False,source="rtabmap",map_id="warehouse",
                         native_session=SID,camera_session=CAM,sequence=1,
                         resolution_m=.1,origin_m=[-2,-2],cells=[[0]*40 for _ in range(40)])
        self.sweep = dict(native_session=SID,camera_session=CAM,states={"F":"clear","L":"unknown","R":"unknown"})
        self.fresh()
        (self.root/"capture.enabled").write_text(SID)
        self.feed = SimpleNamespace(rgbd_serial="fixture",session=CAM,directory=self.root)
        self.ticket = dict(first_map=True,run_id=RUN,epoch="epoch",native_session=SID,code="F")

    def save(self,name,doc):
        (self.root/(name+".json")).write_text(json.dumps(doc))

    def fresh(self):
        now = time.time()
        self.pose.update(timestamp=now,grid_timestamp=now)
        self.data.update(timestamp=now,grid_timestamp=now,sequence=self.pose["sequence"])
        self.sweep.update(timestamp=now)
        self.save("mapping_status",self.pose)
        self.save("local_map",self.data)
        self.save("depth_sweep",self.sweep)
        return now

    def test_provisional_map_never_becomes_verified(self):
        now = self.fresh()
        opts = fm.available(self.pose,self.sweep,self.files,self.active,now)
        self.assertEqual(opts,["F"])
        self.assertEqual(fm.select(self.data,self.pose,opts,[],self.files,now),"F")
        with self.assertRaises(ValueError):
            nav.checked_map(self.data,now)
        self.assertTrue(native_clear(self.ticket,self.feed,self.root))
        self.assertFalse(native_clear(dict(self.ticket,first_map=False),self.feed,self.root))
        self.assertFalse(self.pose["verified"])

    def test_pl_vetoes_missing_or_changed_authority(self):
        self.assertTrue(native_clear(self.ticket,self.feed,self.root))
        for changes in ({"run_id":"else"},{"epoch":"else"},{"native_session":"else"}):
            self.assertFalse(native_clear(dict(self.ticket,**changes),self.feed,self.root))
        for changes in ({"verified":True},{"mode":"localize"},{"tracking_ok":False}):
            self.save("mapping_status",dict(self.pose,**changes))
            self.assertFalse(native_clear(self.ticket,self.feed,self.root))
        self.fresh()
        self.save("control",dict(self.lease,token="new"))
        self.assertFalse(native_clear(self.ticket,self.feed,self.root))

    def test_stale_and_unseen_do_not_move(self):
        self.assertFalse(native_clear(dict(self.ticket,code="L"),self.feed,self.root))
        self.save("depth_sweep",dict(self.sweep,timestamp=time.time()-1))
        self.assertFalse(native_clear(self.ticket,self.feed,self.root))
        self.fresh()
        self.save("mapping_status",dict(self.pose,timestamp=time.time()-1))
        self.assertFalse(native_clear(self.ticket,self.feed,self.root))

    def test_obstacle_and_grid_conflict(self):
        now = self.fresh()
        self.data["cells"][20][28] = 1  # in front swept area
        self.assertIsNone(fm.select(self.data,self.pose,["F"],[],self.files,now))
        self.sweep["states"]["F"]="blocked"
        self.assertEqual(fm.available(self.pose,self.sweep,self.files,self.active,now),[])

    def test_fence_budget_and_battery(self):
        self.pose["x_m"]=4.8
        self.fresh()
        self.assertFalse(native_clear(self.ticket,self.feed,self.root))
        self.pose.update(x_m=0.,distance_travelled_m=2.95)
        self.fresh()
        self.assertFalse(native_clear(self.ticket,self.feed,self.root))
        self.pose["distance_travelled_m"]=0.
        self.fresh()
        self.save("battery_state",dict(last_reading_ts=time.time(),soc_percent=19))
        self.assertFalse(native_clear(self.ticket,self.feed,self.root))

    def test_normal_motion_flag_and_first_map_flag_are_disjoint(self):
        trace=[]
        motion=MotionWindow(threading.RLock(),lambda reason:trace.append("stop"),trace.append)
        self.addCleanup(motion.invalidate)
        def ticket(first):
            self.save("motion_ticket",dict(self.ticket,first_map=first,ticket="test",
                                           epoch=motion.epoch,issued=time.monotonic()))
        with motion.lock:
            ticket(False)
            with self.assertRaises(ValueError):
                motion.step("test",lambda:True,lambda _:True)
            ticket(True)
            with self.assertRaises(ValueError):
                motion.step("test",lambda:True,None)
            self.active["epoch"]=motion.epoch
            self.save("first_map_active",self.active)
            self.fresh()
            ticket(True)
            motion.step("test",lambda:True,lambda d:native_clear(d,self.feed,self.root))
        self.assertEqual(trace,["stop","stop","F"])
        motion.invalidate()
        with patch.dict(os.environ,ROVER_PHASE4_LIVE="1"):
            ticket(True)
            with self.assertRaises(PermissionError):
                motion.step("test",lambda:True,lambda _:True)

    def test_review_configuration_changes_fail_closed(self):
        self.env["allow_first_map_survey"]=False
        self.save("autonomy_envelope",self.env)
        self.assertFalse(native_clear(self.ticket,self.feed,self.root))
        with self.assertRaises(ValueError):
            fm.config(self.root,time.time())

    def test_revoked_survey_and_normal_navigation(self):
        self.assertTrue(native_clear(self.ticket,self.feed,self.root))
        folder=self.root/"first_map_cancels"
        folder.mkdir()
        (folder/(RUN+".json")).write_text("{}")
        self.assertFalse(native_clear(self.ticket,self.feed,self.root))
        self.fresh()
        self.save("mapping_status",dict(self.pose,verified=True,mode="localize"))
        self.assertTrue(native_clear(dict(self.ticket,first_map=False),self.feed,self.root))
        self.assertFalse(native_clear(self.ticket,self.feed,self.root))

    def test_watchdog_stops_without_renewal(self):
        trace=[]
        def halt(reason):
            trace.append(reason)
            motion.invalidate()
        motion=MotionWindow(threading.RLock(),halt,trace.append)
        self.addCleanup(motion.invalidate)
        self.active["epoch"]=motion.epoch
        self.save("first_map_active",self.active)
        self.fresh()
        self.save("motion_ticket",dict(self.ticket,ticket="test",epoch=motion.epoch,issued=time.monotonic()))
        with motion.lock:
            motion.step("test",lambda:True,lambda d:native_clear(d,self.feed,self.root))
        until=time.monotonic()+1
        while len(trace)<2 and time.monotonic()<until:
            time.sleep(.01)
        self.assertEqual(trace,["F","phase4_watchdog"])
        self.assertIsNone(motion.owner)

    def test_run_uses_real_tickets_and_stops_before_saving(self):
        # Load only the new tool and genuine operator_store into a unique
        # simulated package. No import of physical hardware modules.
        pkg="first_map_test_plugin"
        package=ModuleType(pkg)
        package.__path__=[]
        mods={pkg:package}
        for name in ("tools","advanced_tools","arm_state","autonomy_tools"):
            mods[pkg+"."+name]=ModuleType(pkg+"."+name)
        with patch.dict(sys.modules,mods):
            plugin=PROJECT/"hermes_plugin"/"rover_control"
            ops=load_module(pkg+".operator_store",plugin/"operator_store.py")
            core=mods[pkg+".tools"]
            core._arm_transaction_lock=threading.RLock()
            core._arm_stop_generation=0
            core._ARM_MAINTENANCE=False
            core._checked_snapshot=lambda:dict(joints=[0]*6,ext_axes=[0]*3)
            adv=mods[pkg+".advanced_tools"]
            adv.PROJECT=self.root
            adv.handler=lambda fn:fn
            mods[pkg+".arm_state"].ARM_STATE=SimpleNamespace(get=lambda:"READY")
            mods[pkg+".autonomy_tools"].battery=lambda env:None
            runner=load_module(pkg+".first_map_tools",plugin/"first_map_tools.py")
            trace=[]
            last=["S"]
            motion=MotionWindow(threading.RLock(),lambda reason:motion.invalidate(),lambda code:(trace.append(code),last.__setitem__(0,code)))
            self.addCleanup(motion.invalidate)
            def bridge(cmd,**kw):
                if cmd=="get_status":
                    return dict(native_rgbd=True,first_map_live=True,phase4_live=False,mode="MANUAL",
                                precision=True,maintenance_mode=False,metric_active=False,
                                obstacle_tripped=False,scan_hold=None,last_cmd=last[0],
                                drive_pending=bool(motion.owner),motion_epoch=motion.epoch)
                if cmd=="phase4_step":
                    self.fresh()
                    result=motion.step(kw["ticket"],lambda:True,lambda d:native_clear(d,self.feed,self.root))
                    if last[0]=="F":
                        self.pose["x_m"]+=.025
                        self.pose["distance_travelled_m"]+=.025
                        self.pose["sequence"]+=1
                    return result
                if cmd=="stop":
                    trace.append("stop")
                    last[0]="S"
                    motion.invalidate()
                    return {"msg":"ack"}
                raise AssertionError(cmd)
            def observation(files,binding=None,after=None):
                self.fresh()
                return self.pose.copy(),self.data.copy(),self.sweep.copy()
            with patch.object(runner,"bridge",bridge),patch.object(runner,"observation",observation),patch.object(
                    runner.SurveyRun,"close_map",lambda self_:trace.append("save")):
                plan=runner.robot_plan_first_map({})
                with self.assertRaises(ValueError):
                    runner.robot_execute_first_map(dict(plan_id=plan["plan_id"],operator_confirmed=True,control_token="fixture"))
                self.assertEqual(trace, [])
                ops.write(ops.plan_path(plan["plan_id"],"first_map_grants"),
                          dict(plan_sha256=plan["plan_sha256"],reviewed_at=time.time()))
                result=runner.robot_execute_first_map(dict(plan_id=plan["plan_id"],operator_confirmed=True,control_token="fixture"))
                until=time.monotonic()+4
                while time.monotonic()<until:
                    r=runner.robot_get_first_map_progress(dict(run_id=result["run_id"]))
                    if r["state"]!="running":
                        break
                    time.sleep(.02)
                self.assertEqual(r["state"],"saved_partial",r)
                self.assertTrue(r["committed"])
                self.assertEqual(trace,["F","S","F","S","stop","save"])
                self.assertFalse((self.root/fm.ACTIVE).exists())
                self.assertFalse(self.loc["verified"])


if __name__=="__main__":
    unittest.main()
