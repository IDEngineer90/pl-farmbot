"""Execute the actual PL integration functions against fake hardware.
Never import PL3.7.py (its module body opens serial, Tk and RealSense).
"""
import ast
import hashlib
import fcntl
import json
import os
from pathlib import Path
import tempfile
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch
import mission_tracker
from mission_tracker import MissionTracker
from rtk_mission import RtkMission, Policy, PulseWindow, depth_check
from test_rtk_mission import config, fix, depth, wp


class Clock:
    def __init__(self):
        self.base=time.time()
        self.t=0.0
    def time(self):return self.base+self.t
    def monotonic(self):return self.t+10.0


class FakeTimer:
    def __init__(self,*args,**kw):pass
    def start(self):pass
    def cancel(self):pass


class Arduino:
    def __init__(self):
        self.writes=[]
        self.fail_stop=False
    def write(self,b):
        self.writes.append(b)
        if self.fail_stop and b==b"S\n":
            raise OSError("injected write failure")
        return len(b)


class Wiring(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory()
        self.root=Path(self.tmp.name)
        self.clock=Clock()
        self.clock_patch=patch.object(mission_tracker,"time",self.clock)
        self.clock_patch.start()
        self.env_patch=patch.dict(os.environ,{"ROVER_PROJECT_DIR":str(self.root),
                    "ROVER_RUNTIME_DIR":str(self.root/"runtime"),"ROVER_RTK_MISSION_LIVE":"1",
                    "ROVER_GNSS_VO":"1","ROVER_PHASE4_LIVE":"0"})
        self.env_patch.start()
        mf=self.root/"mission.json";mf.write_text('{"mission":[]}')
        self.tr=MissionTracker(mf,self.root/"state.json")
        (self.root/"rtk_mission_config.json").write_text(json.dumps(config(self.clock.time())))
        self.arduino=Arduino()
        self.lock=threading.RLock()
        self.ns=dict(__file__=str(self.root/"PL3.7.py"),os=os,fcntl=fcntl,Path=Path,json=json,time=self.clock,
                     RtkPolicy=Policy,RtkMission=RtkMission,rtk_depth_check=depth_check,hashlib=hashlib,
                     _serial_lock=self.lock,_mission=self.tr,arduino=self.arduino,
                     MODE="MANUAL",RUNNING=True,last_cmd="S",maintenance_mode=False,_local_manual_override=False,_local_direct_recovery=False,_camera_start_error=None,
                     _native_rgbd=False,_first_map_live=False,_rtk_watchdog_ok_at=10.0,
                     _scan_hold=lambda:False,_metric=SimpleNamespace(active=False),
                     _motion=SimpleNamespace(owner=None,invalidate=lambda:None),
                     _active_timed_drive=None,_drive_pulse=SimpleNamespace(deadline=0,cancel=lambda:None),
                     _cancel_active_timed_drive=lambda:None,manual_status=SimpleNamespace(config=lambda **kw:None),
                     prec_btn=SimpleNamespace(config=lambda **kw:None),
                     precision_state={"on":True},_obstacle_tripped_event=threading.Event(),
                     _log_motion_event=lambda *a,**k:None,_log_event=lambda *a,**k:None)
        src=(Path(__file__).resolve().parents[1]/"PL3.7.py").read_text()
        tree=ast.parse(src)
        names={"stop","send_heartbeat","_local_manual_command","_local_release_manual","_manual_write","_manual_stop_outputs","_direct_recovery_active","_manual_block_reason",
               "_local_select_direct","_local_precision_toggle","_depth_trip","_handle_control_command","_dispatch_control_command","_rtk_status","_rtk_interlocks","_rtk_write","_rtk_zero",
               "_rtk_finish","_rtk_start_local","_rtk_tick","_rtk_agent_assist",
               "_rtk_revoke_grant","_rtk_policy_snapshot","_rtk_grant_local","_rtk_activate_agent","_rtk_delete_mission","_rtk_save_mission","_rtk_mission_edit_safe","_rtk_cancel_saved_mission"}
        nodes=[n for n in tree.body if (isinstance(n,ast.FunctionDef) and n.name in names)
               or (isinstance(n,ast.ClassDef) and n.name=="ManualJogBlocked")
               or (isinstance(n,ast.Assign) and any(isinstance(t,ast.Name) and
                   t.id in {"_rtk_session","_rtk_activation_grant","_rtk_action_file","_rtk_stop_failed","_rtk_dispatch_deadline","_rtk_last_status","last_heartbeat"} for t in n.targets))]
        exec(compile(ast.Module(body=nodes,type_ignores=[]),"<PL RTK functions>","exec"),self.ns)
        self.ns["_rtk_window"]=PulseWindow(self.lock,self.ns["_rtk_write"],
                           lambda reason:self.ns["_rtk_finish"](reason,True),self.clock.monotonic,FakeTimer)
        self.position=0;self.blocked=False
        self.ns["_rtk_fix"]=lambda:fix(self.clock.time(),self.position,str(self.clock.t))
        self.ns["_rtk_depth"]=lambda p:depth(self.clock.time(),state="blocked" if self.blocked else "clear")
        self.ns["_rtk_power_ok"]=lambda p:True
        self.ns["_manual_clearance"]=lambda:not self.blocked
        self.jog_durations=[]
        def renew(code,duration):
            self.jog_durations.append(duration)
            self.ns["_manual_write"](code)
        self.ns["_manual_pulse"]=SimpleNamespace(deadline=0,cancel=lambda:None,renew=renew)
    def tearDown(self):
        if self.ns.get("_rtk_session") is not None:
            self.ns["_rtk_finish"]("test cleanup")
        self.env_patch.stop()
        self.clock_patch.stop()
        self.tmp.cleanup()
    def start(self,n):
        self.tr.create([wp(n)])
        self.ns["_rtk_start_local"](self.tr.progress())
        self.assertEqual(self.ns["MODE"],"AUTO")
        self.assertEqual(self.tr.progress()["mission_status"],"running")
    def step(self,t):
        self.clock.t=t
        self.ns["_rtk_tick"]()
    def test_agent_lifecycle_activate_pause_resume_delete(self):
        cfg=config(self.clock.time())|{"allow_agent_activation":True}
        (self.root/"rtk_mission_config.json").write_text(json.dumps(cfg))
        old=self.tr.progress()["mission_id"]
        self.assertEqual(self.ns["_rtk_save_mission"]({"tasks":[wp(0)]})["msg"],"error")
        saved=self.ns["_rtk_save_mission"]({"expected_mission_id":old,"tasks":[wp(0,"p1"),wp(1,"p2")]})
        self.assertEqual(saved["msg"],"mission_progress",saved)
        self.assertEqual(self.ns["_rtk_save_mission"]({"expected_mission_id":saved["mission_id"],"tasks":[wp(3)]})["msg"],"error")
        req={"mission_id":saved["mission_id"]}
        self.assertEqual(self.ns["_rtk_activate_agent"](req,"not_started")["msg"],"error")
        self.assertEqual(self.arduino.writes,[])
        self.assertTrue(self.ns["_rtk_grant_local"](self.tr.progress())["available"])
        started=self.ns["_rtk_activate_agent"](req,"not_started")
        self.assertTrue(started["rtk_motion_authorized"],started)
        self.assertFalse(self.ns["_rtk_status"]()["agent_activation"]["available"])
        for t in (.1,.4,.7,.9,1.1):
            self.step(t)
        self.assertEqual(self.tr.progress()["done_count"],1)
        self.step(1.2)
        self.assertEqual(self.arduino.writes[-1],b"F\n")
        self.assertEqual(self.ns["_rtk_delete_mission"]({**req,"confirm_delete":True})["msg"],"error")
        count=len(self.arduino.writes)
        self.assertEqual(self.ns["_rtk_cancel_saved_mission"](req)["msg"],"error")
        self.assertEqual(len(self.arduino.writes),count)
        self.ns["stop"]("operator_pause")
        paused=self.tr.progress()
        self.assertEqual(paused["mission_status"],"paused")
        self.assertEqual(paused["current_index"],1)
        self.assertEqual(self.ns["_rtk_activate_agent"](req,"paused")["msg"],"error")
        self.ns["_rtk_grant_local"](paused)
        self.clock.t=1.3
        self.assertTrue(self.ns["_rtk_activate_agent"](req,"paused")["rtk_motion_authorized"])
        self.assertEqual(self.tr.progress()["done_count"],1)
        self.assertEqual(self.tr.progress()["current_index"],1)
        self.ns["stop"]("operator_pause")
        self.assertEqual(self.ns["_rtk_delete_mission"]({**req,"confirm_delete":False})["msg"],"error")
        count=len(self.arduino.writes)
        cancelled=self.ns["_rtk_cancel_saved_mission"](req)
        self.assertEqual(cancelled["mission_status"],"cancelled")
        self.assertEqual(len(self.arduino.writes),count)
        deleted=self.ns["_rtk_delete_mission"]({**req,"confirm_delete":True})
        self.assertEqual(deleted["total_tasks"],0)
        self.assertIsNone(deleted["mission_id"])
        restarted=MissionTracker(self.root/"mission.json",self.root/"state.json")
        self.assertEqual(restarted.progress()["tasks_spec"],[])
        self.assertIn("error",restarted.start())
        fresh=self.ns["_rtk_save_mission"]({"expected_mission_id":None,"tasks":[wp(2)]})
        self.assertEqual(fresh["msg"],"mission_progress")
        self.assertNotEqual(fresh["mission_id"],saved["mission_id"])
        self.assertEqual(self.ns["_rtk_delete_mission"]({**req,"confirm_delete":True})["msg"],"error")

    def test_grant_rejects_changed_config_and_stale_id(self):
        cfg=config(self.clock.time())|{"allow_agent_activation":True}
        cfgfile=self.root/"rtk_mission_config.json"
        cfgfile.write_text(json.dumps(cfg))
        saved=self.tr.create([wp(1)])
        self.ns["_rtk_grant_local"](saved)
        self.assertEqual(self.ns["_rtk_activate_agent"]({"mission_id":"old"},"not_started")["msg"],"error")
        cfg["speed_mps"]=.1;cfgfile.write_text(json.dumps(cfg))
        r=self.ns["_rtk_activate_agent"]({"mission_id":saved["mission_id"]},"not_started")
        self.assertEqual(r["msg"],"error")
        self.assertIn("commissioning changed",r["data"])
        self.assertFalse(self.ns["_rtk_status"]()["agent_activation"]["available"])
        self.assertEqual(self.tr.progress()["mission_status"],"not_started")
        self.assertEqual(self.arduino.writes,[])

    def test_actual_pl_functions_commit_arrival(self):
        self.start(0)
        for t in (.1,.4,.7,.9,1.1):
            self.step(t)
        self.assertEqual(self.tr.progress()["mission_status"],"completed")
        self.assertEqual(self.ns["MODE"],"MANUAL")
        self.assertNotIn(b"F\n",self.arduino.writes)
        self.assertIsNone(self.ns["_rtk_action_file"])
    def test_actual_pl_functions_stop_on_obstacle(self):
        self.start(1)
        self.step(.1)
        self.assertIn(b"F\n",self.arduino.writes)
        self.blocked=True
        self.step(.2)
        self.assertEqual(self.arduino.writes[-1],b"S\n")
        self.assertEqual(self.tr.progress()["mission_status"],"paused")
        self.blocked=False
        self.step(.3)
        self.assertEqual(self.arduino.writes[-1],b"S\n")
    def test_actual_pl_detour_stop_turn_then_emergency_latch(self):
        from test_rtk_detours import detour_config, observation
        (self.root/"rtk_mission_config.json").write_text(json.dumps(detour_config(self.clock.time())))
        self.ns["_rtk_depth"]=lambda p:observation(self.clock.time(),
                [(2,0)] if self.blocked else [],self.blocked)
        self.start(5)
        self.step(.1)
        self.assertEqual(self.arduino.writes[-1],b"F\n")
        self.blocked=True
        self.step(.2)
        self.assertEqual(self.arduino.writes[-1],b"S\n")
        self.assertTrue(self.ns["_rtk_status"]()["detour"]["active"])
        self.step(.4)
        self.assertEqual(self.arduino.writes[-1],b"S\n")
        self.step(.75)
        self.assertIn(self.arduino.writes[-1],(b"L\n",b"R\n"))
        self.assertEqual(self.tr.progress()["done_count"],0)
        self.ns["_obstacle_tripped_event"].set()
        self.step(.8)
        self.assertEqual(self.arduino.writes[-1],b"S\n")
        self.assertEqual(self.tr.progress()["mission_status"],"paused")
        self.assertTrue(self.ns["_obstacle_tripped_event"].is_set())
        count=len(self.arduino.writes)
        self.step(.9)
        self.assertEqual(len(self.arduino.writes),count)

    def test_agent_request_stops_and_replans_without_mission_change(self):
        from test_rtk_detours import detour_config, observation
        (self.root/"rtk_mission_config.json").write_text(json.dumps(
            detour_config(self.clock.time(),allow_agent_assist=True)))
        self.ns["_rtk_depth"]=lambda p:observation(self.clock.time(),
                [(2,0)] if self.blocked else [],self.blocked)
        self.start(5)
        self.step(.1)
        self.blocked=True
        self.step(.2)
        self.step(.75)
        self.assertIn(self.arduino.writes[-1],(b"L\n",b"R\n"))
        status=self.ns["_rtk_status"]()
        self.assertTrue(status["detour"]["agent_assist_available"])
        req={k:status[k] for k in ("mission_id","run_id","current_index","event_seq")}
        req["preferred_side"]="right"
        result=self.ns["_rtk_agent_assist"](req)
        self.assertTrue(result["accepted"],result)
        self.assertFalse(result["motion_dispatched"])
        self.assertEqual(self.arduino.writes[-1],b"S\n")
        self.assertEqual(self.tr.progress()["mission_id"],req["mission_id"])
        self.assertEqual(self.tr.progress()["done_count"],0)
        count=len(self.arduino.writes)
        self.assertEqual(self.ns["_rtk_agent_assist"](req)["msg"],"error")
        self.assertEqual(len(self.arduino.writes),count)
        self.step(1.0)
        self.assertEqual(self.arduino.writes[-1],b"S\n")
        self.step(1.3)
        self.assertIn(self.arduino.writes[-1],(b"L\n",b"R\n"))
        self.assertEqual(self.ns["_rtk_status"]()["detour"]["run_attempts"],2)
        self.ns["_obstacle_tripped_event"].set()
        self.step(1.35)
        self.assertEqual(self.tr.progress()["mission_status"],"paused")
        self.assertEqual(self.ns["_rtk_agent_assist"](req)["msg"],"error")
        self.assertEqual(self.arduino.writes[-1],b"S\n")

    def test_local_button_takes_over_rtk_and_blocks_agent_restart(self):
        self.start(5)
        self.step(.1)
        self.assertEqual(self.arduino.writes[-1],b"F\n")
        self.ns["_local_manual_command"]("B")   # first press stops the active owner
        self.assertEqual(self.ns["MODE"],"MANUAL")
        self.assertTrue(self.ns["_local_manual_override"])
        self.assertEqual(self.tr.progress()["mission_status"],"paused")
        self.assertEqual(self.arduino.writes[-2:],[b"S\n",b"X\n"])
        count=len(self.arduino.writes)
        self.step(.2)
        for cmd in ("drive","drive_timed","phase4_step","metric_move","mission_resume"):
            self.assertEqual(self.ns["_handle_control_command"]({"cmd":cmd})["msg"],"error")
        self.assertEqual(len(self.arduino.writes),count)
        self.assertTrue(self.ns["_local_manual_command"]("B"))
        self.assertEqual(self.arduino.writes[-1],b"B\n")
        self.assertFalse(self.ns["_local_release_manual"]())
        self.ns["_local_manual_command"]("S")
        self.assertTrue(self.ns["_local_release_manual"]())
        self.assertFalse(self.ns["_rtk_status"]()["agent_activation"]["available"])

    def test_local_stop_attempted_even_with_fault_and_blocks_direction(self):
        self.ns["_rtk_stop_failed"]=True
        self.ns["_local_manual_command"]("S")
        self.assertEqual(self.arduino.writes[-2:],[b"S\n",b"X\n"])
        self.assertFalse(self.ns["_local_manual_command"]("F"))
        self.assertFalse(self.ns["_local_release_manual"]())

    def test_manual_jog_does_not_need_gnss_or_mapping_but_depth_is_required(self):
        self.ns["_native_rgbd"]=True
        self.ns["_rtk_fix"]=lambda:None
        self.ns["_local_manual_command"]("S")
        self.blocked=True
        self.assertFalse(self.ns["_local_manual_command"]("F"))
        self.blocked=False
        self.assertTrue(self.ns["_local_manual_command"]("F"))
        self.assertEqual(self.arduino.writes[-1],b"F\n")

    def test_depth_loss_during_repeat_jog_stops_instead_of_canceling_only_timer(self):
        self.ns["_local_manual_command"]("S")
        self.assertTrue(self.ns["_local_manual_command"]("F"))
        self.blocked=True
        self.assertFalse(self.ns["_local_manual_command"]("F"))
        self.assertEqual(self.arduino.writes[-2:],[b"S\n",b"X\n"])
        self.assertEqual(self.ns["last_cmd"],"S")

    def test_direct_recovery_ignores_depth_veto_but_keeps_warning(self):
        self.start(5)
        self.step(.1)
        self.blocked=True
        self.ns["_native_rgbd"]=True
        self.ns["_rtk_fix"]=lambda:None
        self.assertTrue(self.ns["_local_select_direct"](True))
        self.assertEqual(self.tr.progress()["mission_status"],"paused")
        self.ns["_depth_trip"]("obstacle")
        self.assertTrue(self.ns["_obstacle_tripped_event"].is_set())
        self.assertTrue(self.ns["_local_manual_command"]("B"))
        self.assertEqual(self.jog_durations[-1],.20)
        self.assertEqual(self.arduino.writes[-1],b"B\n")
        self.ns["_depth_trip"]("stale_depth")
        self.assertEqual(self.arduino.writes[-1],b"B\n")
        self.assertEqual(self.ns["_handle_control_command"]({"cmd":"drive","dir":"forward"})["msg"],"error")
        self.ns["_local_manual_command"]("S")
        self.assertEqual(self.arduino.writes[-2:],[b"S\n",b"X\n"])

    def test_direct_recovery_camera_never_called_and_camera_less_boot_no_release(self):
        self.ns["_camera_start_error"]="camera unavailable"
        self.ns["_local_manual_override"]=True
        self.ns["_manual_clearance"]=lambda: (_ for _ in ()).throw(RuntimeError("no camera"))
        self.assertTrue(self.ns["_local_select_direct"](True))
        self.assertTrue(self.ns["_local_manual_command"]("L"))
        self.ns["_local_manual_command"]("S")
        self.assertFalse(self.ns["_local_release_manual"]())

    def test_direct_recovery_requires_low_speed_and_hardware_watchdog(self):
        self.assertTrue(self.ns["_local_select_direct"](True))
        self.ns["precision_state"]["on"]=False
        self.assertFalse(self.ns["_local_manual_command"]("F"))
        self.assertTrue(self.ns["_local_precision_toggle"]())
        self.assertEqual(self.arduino.writes[-1],b"P\n")
        self.ns["_rtk_watchdog_ok_at"]=0
        self.assertFalse(self.ns["_local_manual_command"]("F"))
        self.ns["_rtk_watchdog_ok_at"]=self.clock.monotonic()
        self.ns["_scan_hold"]=lambda:"scan-active"
        self.assertTrue(self.ns["_local_manual_command"]("F"))
        self.ns["_local_manual_command"]("S")
        self.ns["_rtk_stop_failed"]=True
        self.assertFalse(self.ns["_local_manual_command"]("F"))
        self.ns["_local_manual_command"]("S")
        self.assertEqual(self.arduino.writes[-2:],[b"S\n",b"X\n"])

    def test_scan_hold_never_vetoes_local_precision_or_steering(self):
        self.ns["_scan_hold"]=lambda:"scan-active"
        self.assertTrue(self.ns["_local_select_direct"](True))
        self.ns["precision_state"]["on"]=False
        self.assertTrue(self.ns["_local_precision_toggle"]())
        self.blocked=True
        self.assertTrue(self.ns["_local_manual_command"]("B"))
        self.assertEqual(self.arduino.writes[-1],b"B\n")
        self.assertEqual(self.ns["_scan_hold"](),"scan-active")
        self.assertEqual(self.ns["_handle_control_command"]({"cmd":"drive","dir":"forward"})["msg"],"error")
        self.assertEqual(self.ns["_handle_control_command"]({"cmd":"capture_image","scan_id":"scan-active"})["msg"],"error")
        self.ns["_local_manual_command"]("S")
        self.assertFalse(self.ns["_local_release_manual"]()) # keep automation locked
        self.assertTrue(self.ns["_local_select_direct"](False))
        self.blocked=False
        self.assertTrue(self.ns["_local_manual_command"]("F")) # assisted manual also ignores scan permission

    def test_switching_to_assisted_restores_depth_veto_and_release_clears_direct(self):
        self.assertTrue(self.ns["_local_select_direct"](True))
        self.assertTrue(self.ns["_local_manual_command"]("F"))
        self.assertTrue(self.ns["_local_select_direct"](False))
        self.blocked=True
        self.assertFalse(self.ns["_local_manual_command"]("F"))
        self.assertTrue(self.ns["_local_select_direct"](True))
        self.assertTrue(self.ns["_local_release_manual"]())
        self.assertFalse(self.ns["_local_direct_recovery"])

    def test_faulty_mission_storage_does_not_prevent_local_stop_or_jog(self):
        self.ns["_mission"]=SimpleNamespace(progress=lambda: (_ for _ in ()).throw(OSError("disk failure")),
                                            pause=lambda reason: (_ for _ in ()).throw(OSError("disk failure")))
        self.assertTrue(self.ns["_local_select_direct"](True))
        self.assertTrue(self.ns["_local_manual_command"]("F"))
        self.assertEqual(self.arduino.writes[-1],b"F\n")

    def test_local_stop_attempts_aux_even_if_base_stop_fails(self):
        self.arduino.fail_stop=True
        self.assertFalse(self.ns["_local_manual_command"]("S"))
        self.assertEqual(self.arduino.writes[-2:],[b"S\n",b"X\n"])
        self.assertTrue(self.ns["_rtk_stop_failed"])
        self.assertFalse(self.ns["_local_release_manual"]())

    def test_operator_stop_latches_and_failed_stop_withholds_heartbeat(self):
        self.start(1)
        self.step(.1)
        self.arduino.fail_stop=True
        self.ns["stop"]("operator_stop")
        self.assertTrue(self.ns["_rtk_stop_failed"])
        self.assertEqual(self.tr.progress()["mission_status"],"paused")
        self.clock.t=1
        count=len(self.arduino.writes)
        self.ns["send_heartbeat"]()
        self.assertEqual(len(self.arduino.writes),count)


if __name__=="__main__":
    unittest.main()
