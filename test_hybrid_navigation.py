"""Synthetic fixes, depth sectors and ticket routing; no robot hardware."""
import importlib.util
import os
from pathlib import Path
import tempfile
import threading
import time
from types import ModuleType, SimpleNamespace
from contextlib import nullcontext
import unittest
from unittest.mock import Mock, patch
import json

import hybrid_navigation as nav


CFG = dict(verified=True, outdoor_depth_coverage_verified=True,
           heading_quality=1, heading_offset_deg=0, turn_sign=1,
           fence_center=[45., -93.], fence_radius_m=100,
           max_fix_age_s=1, arrival_radius_m=.25, clearance_m=1,
           emergency_distance_m=.3, heading_deadband_deg=12)
GPS = dict(rtk_fixed=True, heading_fresh=True, heading_quality=1,
           lat=45., lon=-93., fix_age_s=.1, heading_age_s=.1, heading_deg=0.)
GOAL = [45.0001, -93.]


def depth(left=3., center=3., right=3.):
    return dict(fresh=True, zones={k: dict(state="unknown" if v is None else "clear" if v>1 else "blocked",
                                           distance_m=v) for k,v in zip(("left","center","right"), (left,center,right))})


class TestDecision(unittest.TestCase):
    def test_gps_priority_and_rtab_fallback(self):
        self.assertEqual(nav.source(GPS, CFG, True), "rtk_gps")
        for lost in (dict(GPS, rtk_fixed=False), dict(GPS, fix_age_s=2),
                     dict(GPS, heading_quality=0), dict(GPS, heading_fresh=False), None):
            self.assertEqual(nav.source(lost, CFG, True), "rtabmap")
            self.assertEqual(nav.source(lost, CFG, False), "unavailable")
            self.assertEqual(nav.decision(lost, CFG, GOAL, depth())[0], "S")

    def test_commands(self):
        self.assertEqual(nav.decision(GPS, CFG, GOAL, depth()), ("F", "navigate"))
        self.assertEqual(nav.decision(dict(GPS, heading_deg=90), CFG, GOAL, depth())[0], "L")
        self.assertEqual(nav.decision(GPS, CFG, GOAL, depth(center=.7, left=2, right=4)), ("R", "avoid"))
        self.assertEqual(nav.decision(GPS, CFG, GOAL, depth(center=.2))[0], "S")
        self.assertEqual(nav.decision(GPS, CFG, GOAL, depth(left=None))[0], "S")
        self.assertEqual(nav.decision(GPS, CFG, GOAL, dict(depth(), fresh=False))[0], "S")
        self.assertEqual(nav.decision(GPS, CFG, [45., -93.], depth()), ("S","arrived"))
        self.assertEqual(nav.decision(GPS, CFG, [46., -93.], depth()), ("S","outside_gps_fence"))
        self.assertEqual(nav.source(GPS, dict(CFG, verified=False), True), "rtabmap")


class TestTickets(unittest.TestCase):
    def test_gps_ticket_requires_explicit_mode_and_dedicated_guard(self):
        p = Path(__file__).with_name("phase4_bridge.py").resolve()
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            spec = importlib.util.spec_from_file_location("bridge_test", p)
            mod = importlib.util.module_from_spec(spec)
            with patch.dict("sys.modules", {"localization_producer": SimpleNamespace(runtime=lambda:root)}):
                spec.loader.exec_module(mod)
            halt, write = Mock(), Mock()
            mw = mod.MotionWindow(threading.RLock(), halt, write)
            def issue(gps=True):
                (root/"motion_ticket.json").write_text(json.dumps(dict(ticket="t", epoch=mw.epoch,
                    run_id="run", issued=time.monotonic(), code="F", gps_outdoor=gps)))
            with patch.dict(os.environ, {"ROVER_PHASE4_LIVE":"1","ROVER_FIRST_MAP_LIVE":"0","ROVER_GNSS_NAV":"0"}), patch("threading.Timer"):
                issue()
                with self.assertRaises(ValueError):
                    mw.step("t", lambda:True, native_guard=lambda d:True, gps_guard=lambda d:True, gps_safe=lambda:True)
                write.assert_not_called()
                os.environ["ROVER_GNSS_NAV"]="1"
                issue()
                with self.assertRaises(ValueError):
                    mw.step("t", lambda:True, native_guard=lambda d:True, gps_guard=lambda d:False, gps_safe=lambda:True)
                write.assert_not_called()
                issue()
                mw.step("t", lambda:False, native_guard=lambda d:False, gps_guard=lambda d:True, gps_safe=lambda:True)
                write.assert_called_once_with("F")
                mw.invalidate()
                issue(gps=False)
                with self.assertRaises(ValueError):
                    mw.step("t", lambda:True, native_guard=lambda d:False, gps_guard=lambda d:True, gps_safe=lambda:True)
                self.assertEqual(write.call_count, 1)


class TestHandoff(unittest.TestCase):
    def test_lost_fix_stops_before_previewing_same_mapped_goal(self):
        package = ModuleType("test_rover_control")
        package.__path__ = []
        path = Path(__file__).parent / "hermes_plugin/rover_control/gps_navigation_tools.py"
        spec = importlib.util.spec_from_file_location("test_rover_control.gps_navigation_tools", path)
        mod = importlib.util.module_from_spec(spec)
        events = []
        receipts = []
        plan = dict(plan_id="p", plan_sha256="hash", created_at=time.time()-1,
                    goal=GOAL, start=[GPS["lat"],GPS["lon"]], gps_config=CFG,
                    envelope={"max_duration_s":30,"max_distance_m":50}, epoch="epoch", arm_epoch=1,
                    lease_digest="lease", fallback_goal={"map_id":"barn","x_m":2,"y_m":3,"yaw_deg":0})
        grant_path = Mock()
        ops = SimpleNamespace(action_lock=nullcontext, load_plan=lambda _:plan, digest=lambda _:"lease",
                    lease=lambda:{"owner":"test"}, authorize=lambda _:None, plan_path=lambda *a:grant_path,
                    read=lambda *a:{"plan_sha256":"hash","reviewed_at":time.time()-.1},
                    write=lambda p,r:receipts.append(dict(r)))
        core = SimpleNamespace(_arm_transaction_lock=nullcontext())
        adv = SimpleNamespace(handler=lambda f:f, navigation_context=lambda:({"map_id":"barn"},{},{}))
        def require(ok, why):
            if not ok: raise ValueError(why)
        def propose(*a):
            events.append("preview")
            return {"plan_id":"map_plan"}
        modules = {"test_rover_control":package,
                   "test_rover_control.operator_store":ops, "test_rover_control.tools":core,
                   "test_rover_control.advanced_tools":adv,
                   "test_rover_control.arm_state":SimpleNamespace(ARM_STATE=Mock()),
                   "test_rover_control.autonomy_tools":SimpleNamespace(battery=lambda _:None,propose=propose),
                   "autonomy_envelope":SimpleNamespace(require=require, check_config=Mock(),arm_parked=Mock(),check_goal=Mock())}
        fixes = iter([GPS, dict(GPS, rtk_fixed=False)])
        def bridge(cmd, **kw):
            events.append(cmd)
            if cmd=="get_gps": return next(fixes)
            if cmd=="stop": return {"msg":"ack"}
            if cmd=="get_navigation_source": return {"rtabmap_ready":True}
            raise AssertionError(cmd)
        with patch.dict("sys.modules", modules):
            spec.loader.exec_module(mod)
            mod.config=lambda:(CFG,plan["envelope"])
            mod.check_platform=Mock()
            mod.check_arm=Mock()
            mod.bridge=bridge
            mod.run(plan,"token","run",threading.Event())
        self.assertEqual(events, ["get_gps","get_gps","stop","get_navigation_source","preview"])
        self.assertEqual(receipts[-1]["state"], "handoff_required")
        self.assertEqual(receipts[-1]["next_source"], "rtabmap")
        self.assertEqual(receipts[-1]["fallback_preview"]["plan_id"], "map_plan")


if __name__ == "__main__":
    unittest.main()
