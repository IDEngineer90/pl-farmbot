import ast
import json
from pathlib import Path
import tempfile
import threading
import time
import unittest

from mission_tracker import MissionTracker
from rtk_mission import Policy, RtkMission, PulseWindow, distance
from nmea_rtk import parse_gga, parse_hpr, newer_epoch
import goal_coordinator as gc

LAT,LON=40.0,-75.0  # synthetic test positions only

def target(n):
    return (LAT+n/111195.0,LON)

def config(now):
    return dict(commissioned=True,camera_geometry_verified=True,stationary_arm_secured=True,
                auxiliary_isolated=True,precision_speed_measured=True,local_stop_tested=True,reviewed_at=now-1,
                valid_until=now+120,origin_lat=LAT,origin_lon=LON,radius_m=15,
                max_distance_m=20,max_duration_s=90,position_error_m=.05,
                stopping_margin_m=.3,speed_mps=.2,clearance_m=1,min_soc=30,
                heading_qualities=[4],heading_offset_deg=0,turn_sign=1,
                allow_turns=False,turn_swept_area_verified=False)

def fix(now,n=0,epoch="a",heading=0,**kw):
    a,b=target(n)
    return dict(lat=a,lon=b,fix_quality=4,heading_quality=4,heading_deg=heading,
                satellites=15,hdop=.8,fix_epoch=epoch,heading_epoch=epoch,
                fix_ts=now,heading_ts=now)|kw

def depth(now,**kw):
    return dict(fresh=True,state="clear",frame_timestamp=now,clearance_m=1,
                zones={k:dict(state="clear",distance_m=2,valid_fraction=.95) for k in ("left","center","right")})|kw

def wp(n,ident="a"):
    a,b=target(n)
    return dict(id=ident,type="goto",lat=a,lon=b,radius_m=.25)

def checksum(p):
    c=0
    for ch in p: c^=ord(ch)
    return "$"+p+"*"+format(c,"02X")

class RtkTests(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory()
        root=Path(self.tmp.name)
        self.mfile=root/"mission.json"
        self.sfile=root/"state.json"
        self.mfile.write_text(json.dumps({"mission":[wp(1)]}))
        self.tr=MissionTracker(self.mfile,self.sfile)
        self.now=time.time()
        self.policy=Policy.from_dict(config(self.now),self.now)
    def tearDown(self):
        self.tmp.cleanup()
    def begin(self,tasks=None,initial=0,heading=0,policy=None):
        if tasks: self.assertNotIn("error",self.tr.create(tasks))
        self.tr.start()
        controller=RtkMission(self.tr.progress(),policy or self.policy,fix(self.now,initial,heading=heading),
                              depth(self.now),self.now,0)
        self.tr.start_current()
        return controller
    def tick(self,c,t,n=0,epoch=None,heading=0,**kw):
        wall=self.now+t
        f=fix(wall,n,epoch or str(t),heading,**kw)
        return c.tick(self.tr.progress(),f,depth(wall),wall,t)
    def arrive(self,c,n):
        # Start inside radius for contract test, then three distinct post-stop fixes.
        self.assertEqual(self.tick(c,.1,n)["state"],"VERIFYING")
        self.assertEqual(self.tick(c,.4,n)["state"],"VERIFYING")
        self.assertEqual(self.tick(c,.7,n)["state"],"VERIFYING")
        self.assertEqual(self.tick(c,.9,n)["state"],"VERIFYING")
        result=self.tick(c,1.1,n)
        self.assertEqual(result["state"],"ARRIVED")
        # MissionTracker uses actual wall time for stale evidence.
        result["arrival"]["observed_at"]=time.time()
        saved=self.tr.complete_gps(c.mission_id,self.tr.progress()["current_task"]["id"],result["arrival"])
        self.assertNotIn("error",saved)
        return saved
    def test_delete_checkpoint_does_not_reload_legacy_template(self):
        self.tr.create([wp(1)])
        mid=self.tr.progress()["mission_id"]
        self.tr.start()
        self.assertIn("error",self.tr.delete(mid))
        self.tr.pause()
        self.assertIn("error",self.tr.delete("old"))
        result=self.tr.delete(mid)
        self.assertEqual(result["tasks_spec"],[])
        self.assertIsNone(result["mission_id"])
        reloaded=MissionTracker(self.mfile,self.sfile)
        self.assertEqual(reloaded.progress()["tasks_spec"],[])
        self.assertIn("error",reloaded.start())
        self.assertNotIn("error",reloaded.create([wp(2)]))

    def test_waypoint_arrival_requires_distinct_post_stop_fixes(self):
        c=self.begin([wp(0)],initial=0)
        self.assertEqual(self.tick(c,.1,0)["code"],"S")
        for i in range(1,5):
            # Same epoch cannot inflate arrival counter.
            self.tick(c,.1+i*.2,0,epoch="0.1")
        self.assertEqual(len(c.arrival_samples),0)
        self.assertNotIn("error",self.tr.pause())
        self.assertEqual(self.tr.progress()["done_count"],0)
    def test_two_waypoints_single_authority(self):
        c=self.begin([wp(0,"first"),wp(.15,"second")],initial=0)
        saved=self.arrive(c,0)
        self.assertEqual(saved["current_task"]["id"],"second")
        self.assertEqual(c.advance(saved)["state"],"NAVIGATING")
        self.tr.start_current()
        # Second waypoint uses same tracker; close enough to second.
        w=self.now+1.5
        c.tick(self.tr.progress(),fix(w,.15,"next"),depth(w),w,1.5)
        for t in (2.1,2.3,2.5):
            w=self.now+t
            r=c.tick(self.tr.progress(),fix(w,.15,str(t)),depth(w),w,t)
        self.assertEqual(r["state"],"ARRIVED")
        r["arrival"]["observed_at"]=time.time()
        saved=self.tr.complete_gps(c.mission_id,"second",r["arrival"])
        self.assertEqual(saved["done_count"],2)
        self.assertEqual(c.advance(saved)["state"],"COMPLETED")
    def test_mixed_mission_await_action_not_skip(self):
        c=self.begin([wp(0),{"id":"action","type":"action","steps":[]},wp(2,"after")])
        saved=self.arrive(c,0)
        self.assertEqual(c.advance(saved)["state"],"AWAIT_ACTION")
        self.assertEqual(self.tr.progress()["current_task"]["id"],"action")
        self.assertEqual(self.tr.progress()["mission_status"],"running")
    def test_external_cannot_fake_arrival(self):
        self.begin()
        self.assertIn("error",self.tr.complete_current("done"))
        self.assertIn("error",self.tr.complete_gps(self.tr.progress()["mission_id"],"a",{}))
    def test_persist_restart_pauses(self):
        self.begin()
        other=MissionTracker(self.mfile,self.sfile)
        self.assertEqual(other.progress()["mission_status"],"paused")
        self.assertEqual(other.progress()["current_index"],0)
        self.assertEqual(other.progress()["pause_reason"],"controller_restart")
    def test_active_replacement_refused(self):
        self.begin()
        self.assertIn("error",self.tr.create([wp(3)]))
        self.assertIn("error",self.tr.reset())
    def test_gps_loss_stops_permanently(self):
        c=self.begin()
        self.assertEqual(self.tick(c,.1)["code"],"F")
        self.assertEqual(self.tick(c,.2,fix_quality=5)["state"],"HOLD")
        self.assertEqual(self.tick(c,.3)["code"],"S")
        self.assertEqual(self.tr.progress()["done_count"],0)
    def test_stale_heading(self):
        c=self.begin()
        self.assertEqual(self.tick(c,.1,heading_ts=self.now-2)["reason"],"GNSS_STALE")
    def test_unknown_heading_quality(self):
        c=self.begin()
        self.assertEqual(self.tick(c,.1,heading_quality=2)["reason"],"HEADING_QUALITY_UNVERIFIED")
    def test_stale_depth_and_obstacle(self):
        for bad in (depth(self.now-1),depth(self.now,state="blocked")):
            c=RtkMission((self.tr.start() if self.tr.progress()["mission_status"]=="not_started"
                          else self.tr.progress()),self.policy,fix(self.now),depth(self.now),self.now,0)
            self.tr.start_current()
            r=c.tick(self.tr.progress(),fix(self.now+.1),bad,self.now+.1,.1)
            self.assertEqual(r["code"],"S")
            self.assertEqual(r["state"],"HOLD")
    def test_coverage_unknown(self):
        c=self.begin()
        bad=depth(self.now)
        bad["zones"]["left"]["valid_fraction"]=.2
        r=c.tick(self.tr.progress(),fix(self.now),bad,self.now,.1)
        self.assertEqual(r["reason"],"DEPTH_COVERAGE_INSUFFICIENT")
    def test_interlock_loss(self):
        c=self.begin()
        self.assertEqual(c.tick(self.tr.progress(),fix(self.now),depth(self.now),self.now,.1,False)["code"],"S")
    def test_turn_disabled_requires_review(self):
        c=self.begin(heading=90)
        self.assertEqual(self.tick(c,.1,heading=90)["reason"],"TURN_REQUIRES_REVIEWED_SWEEP")
    def test_turn_sign_and_direction_neutral(self):
        p=Policy.from_dict(config(self.now)|{"allow_turns":True,"turn_swept_area_verified":True},self.now)
        c=self.begin(policy=p)
        self.assertEqual(self.tick(c,.1)["code"],"F")
        self.assertEqual(self.tick(c,.2,heading=90)["code"],"S")
        self.assertEqual(self.tick(c,.6,heading=90)["code"],"L")
    def test_route_and_geofence_reject(self):
        self.tr.create([wp(40)])
        self.tr.start()
        with self.assertRaisesRegex(ValueError,"WAYPOINT_OUTSIDE"):
            RtkMission(self.tr.progress(),self.policy,fix(self.now),depth(self.now),self.now,0)
    def test_position_jump(self):
        c=self.begin()
        self.assertEqual(self.tick(c,.1,n=3)["reason"],"GNSS_POSITION_JUMP")
    def test_stall_holds(self):
        c=self.begin()
        self.tick(c,.1)
        self.assertEqual(self.tick(c,4.2)["reason"],"NO_MEASURED_FORWARD_PROGRESS")
    def test_pause_does_not_auto_resume(self):
        c=self.begin()
        self.tr.pause()
        self.assertEqual(self.tick(c,.1)["state"],"HOLD")
        self.tr.resume()
        self.assertEqual(self.tick(c,.2)["code"],"S")
    def test_commissioning_defaults_refuse(self):
        with self.assertRaises(ValueError):
            Policy.from_dict(config(self.now)|{"commissioned":False},self.now)
        with self.assertRaises(ValueError):
            Policy.from_dict(config(self.now)|{"allow_turns":True},self.now)
    def test_nmea_checksum_duplicate_epoch_format_and_no_fix(self):
        good=checksum("GNGGA,123456.000,4000.0000,N,07500.0000,W,4,18,0.8,10,M,0,M,,")
        self.assertEqual(parse_gga(good)["epoch"],"123456")
        self.assertEqual(parse_gga(good)["quality"],4)
        with self.assertRaises(ValueError): parse_gga(good[:-2]+"ZZ")
        loss=checksum("GNGGA,123457,,,,,0,00,,0,M,0,M,,")
        self.assertIsNone(parse_gga(loss)["lat"])
        self.assertEqual(parse_hpr(checksum("GNHPR,123456.0,90,0,0,4,16"))["heading"],90)
    def test_receiver_epochs_reject_duplicates_and_replay(self):
        self.assertFalse(newer_epoch("123456.0","123456"))
        self.assertFalse(newer_epoch("123455","123456"))
        self.assertTrue(newer_epoch("123456.1","123456"))
        self.assertTrue(newer_epoch("000000.1","235959.9"))
    def test_pulse_watchdog_and_old_timer(self):
        timers,commands,expired=[],[],[]
        now=[0.0]
        class Timer:
            def __init__(self,d,fn,args): self.fn,self.args=fn,args;timers.append(self)
            def start(self): pass
            def cancel(self): pass
            def fire(self): self.fn(*self.args)
        win=PulseWindow(threading.RLock(),commands.append,expired.append,lambda:now[0],Timer)
        self.assertTrue(win.renew("F"))
        now[0]=.1
        self.assertTrue(win.renew("F"))
        timers[0].fire()
        self.assertFalse(expired)
        timers[1].fire()
        self.assertEqual(expired,["rtk_motion_watchdog"])
    def test_pulse_cannot_renew_after_deadline(self):
        class Timer:
            def __init__(self,*a,**k): pass
            def start(self): pass
            def cancel(self): pass
        now=[0.0];commands=[];expired=[]
        win=PulseWindow(threading.RLock(),commands.append,expired.append,lambda:now[0],Timer)
        win.renew("F")
        now[0]=.31
        self.assertFalse(win.renew("F"))
        self.assertEqual(commands,["F"])
        self.assertEqual(expired,["rtk_motion_deadline"])
    def test_pl_wiring_not_legacy(self):
        p=Path(__file__).resolve().parents[1]/"PL3.7.py"
        tree=ast.parse(p.read_text())
        self.assertFalse(any(isinstance(n,ast.Attribute) and isinstance(n.value,ast.Name)
                             and n.value.id=="gnss_rtk" and n.attr in ("MISSION","waypoint_index","save_progress")
                             for n in ast.walk(tree)))
        self.assertTrue(any(isinstance(n,ast.Attribute) and n.attr=="complete_gps" for n in ast.walk(tree)))


class GoalTrackingTests(unittest.TestCase):
    def test_stage_and_track_exact_tracker(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d)
            mf=root/"mission.json"
            mf.write_text('{"mission":[]}')
            tr=MissionTracker(mf,root/"state.json")
            class Fake:
                def get(self,cmd):
                    if cmd=="get_gps":
                        return dict(msg="gps",mock=False,verified=False,lat=LAT,lon=LON,heading_deg=0,
                                    fix_quality=4,fix_age_s=.1,heading_age_s=.1)
                    return dict(msg="mission_progress",**tr.progress())
                def prepare_mission(self,tasks,runtime):
                    return dict(msg="mission_progress",**tr.create(tasks))
            c=gc.Coordinator(root/"coordinator.sqlite",gc.Observer(Fake()),root)
            try:
                gid=c.submit("waypoints",{"waypoints":[{"lat":LAT,"lon":LON,"radius_m":.25}]})
                c.tick();c.tick()
                staged=c.stage_rtk(gid)
                self.assertEqual(staged["state"],"tracking_rtk")
                self.assertEqual(staged["run_id"],tr.progress()["mission_id"])
                self.assertEqual(tr.progress()["mission_status"],"not_started")
                tr.start();tr.start_current()
                self.assertEqual(c.poll_rtk(gid)["state"],"tracking_rtk")
                t=tr.progress()["current_task"]
                proof=dict(fix_quality=4,stationary_command=True,fix_count=3,fix_epochs=["a","b","c"],
                           lat=LAT,lon=LON,distance_m=0,observed_at=time.time())
                tr.complete_gps(tr.progress()["mission_id"],t["id"],proof)
                self.assertEqual(c.poll_rtk(gid)["state"],"completed")
            finally: c.close()


if __name__=="__main__":
    unittest.main()
