"""No robot hardware: mission claim/commit, source and recovery policy, worker sequencing."""
import importlib.util
from pathlib import Path
from types import ModuleType, SimpleNamespace
import tempfile
import unittest
from unittest.mock import patch, Mock
import mission_tracker as tracker
import mission_navigation as nav

MAP = dict(map_id="barn", x_m=1., y_m=2., yaw_deg=0.)
TASK = dict(id="wp", type="goto", lat=45., lon=-93., radius_m=.5, map_goal=MAP)
GPS = dict(navigation_source="rtk_gps", rtabmap_ready=True)
INDOOR = dict(navigation_source="rtabmap", rtabmap_ready=True)
NONE = dict(navigation_source="unavailable", rtabmap_ready=False)
OWNER = "a"*32


class TrackerTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.patch = patch.object(tracker, "STATE_FILE", str(Path(self.temp.name)/"state.json"))
        self.patch.start()
        self.addCleanup(self.patch.stop)
        with patch.object(tracker, "_load_mission_tasks", return_value=[TASK, dict(id="arm", type="action")]):
            self.t = tracker.MissionTracker()
        self.t.start()
        self.t.claim_navigation(OWNER)
        self.mid = self.t.progress()["mission_id"]

    def step(self, op, idx=0, task="wp"):
        return self.t.navigation_step(OWNER, self.mid, idx, task, op)

    def test_claim_blocks_manual_progress_and_replacement(self):
        for result in (self.t.claim_navigation("b"*32), self.t.create([TASK]),
                       self.t.reset(), self.t.start_current(), self.t.complete_current("done")):
            self.assertIn("error", result)
        self.assertEqual(self.t.progress()["current_index"], 0)

    def test_commit_exact_task_once(self):
        self.assertIn("error", self.step("arrived"))
        self.assertNotIn("error", self.step("start"))
        self.assertIn("error", self.step("arrived", task="wrong"))
        self.assertNotIn("error", self.step("arrived"))
        self.assertEqual(self.t.progress()["current_task"]["type"], "action")
        self.assertIn("error", self.step("arrived"))
        self.assertIn("error", self.step("start", 1, "arm"))
        self.t.release_navigation(OWNER)
        self.assertNotIn("error", self.t.start_current())

    def test_pause_revokes_owner_and_prevents_late_commit(self):
        self.step("start")
        self.t.pause()
        self.t.resume()
        self.assertIn("error", self.step("arrived"))
        self.assertEqual(self.t.progress()["current_task"]["status"], "in_progress")
        self.assertIsNone(self.t.progress()["navigation_owner"])

    def test_restart_keeps_claim_until_explicit_pause(self):
        t = tracker.MissionTracker()
        self.assertEqual(t.progress()["navigation_owner"], OWNER)
        self.assertIn("error", t.claim_navigation("b"*32))
        t.pause()
        t.resume()
        self.assertNotIn("error", t.claim_navigation("b"*32))


class PolicyTest(unittest.TestCase):
    def test_gps_priority_and_map_fallback(self):
        self.assertEqual(nav.select(TASK, GPS)["source"], "rtk_gps")
        self.assertEqual(nav.select(TASK, INDOOR)["goal"], MAP)
        self.assertEqual(nav.select(TASK, GPS, map_only=True)["source"], "rtabmap")
        with self.assertRaises(ValueError):
            nav.select(TASK, NONE)
        with self.assertRaises(ValueError):
            nav.select({k:v for k,v in TASK.items() if k != "map_goal"}, INDOOR)

    def test_map_only_when_gps_present_and_bad_frame_rejected(self):
        self.assertEqual(nav.select(dict(type="goto", map_goal=MAP), GPS)["source"], "rtabmap")
        with self.assertRaises(ValueError):
            nav.select(dict(TASK, map_goal={"x_m":1}), INDOOR)

    def test_recovery_boundary(self):
        goal = nav.recovery_goal(MAP, INDOOR)
        self.assertAlmostEqual(nav.short_detour(goal, [1., 1.5]), .5)
        with self.assertRaises(ValueError):
            nav.short_detour(goal, [0., 0.])
        with self.assertRaises(ValueError):
            nav.recovery_goal({"direction":"backward"}, INDOOR)
        with self.assertRaises(ValueError):
            nav.recovery_goal({"lat":45., "lon":-93.}, INDOOR)
        self.assertFalse(nav.terminal_success("rtabmap", {"state":"done", "dry_run":True}))
        self.assertFalse(nav.terminal_success("rtk_gps", {"state":"handoff_required"}))

    def test_progress_watch(self):
        w = nav.ProgressWatch()
        self.assertFalse(w.blocked(0, 5))
        self.assertFalse(w.blocked(15, 4.9))
        self.assertTrue(w.blocked(20, 4.9))
        self.assertFalse(w.blocked(21, 4.7))
        self.assertTrue(w.blocked(41, 4.7))


class WorkerTest(unittest.TestCase):
    def setUp(self):
        pkg = ModuleType("fake_rover_control")
        pkg.__path__ = []
        self.records = []
        ops = SimpleNamespace(write=lambda p,d:self.records.append(dict(d)), plan_path=lambda *a:None,
                              authorize=lambda t:None)
        def require(ok, reason):
            if not ok:
                raise ValueError(reason)
        modules = {"autonomy_envelope":SimpleNamespace(require=require), "fake_rover_control":pkg,
                   "fake_rover_control.operator_store":ops, "fake_rover_control.tools":SimpleNamespace(),
                   "fake_rover_control.advanced_tools":SimpleNamespace(handler=lambda f:f, unpack=lambda f:f),
                   "fake_rover_control.autonomy_tools":SimpleNamespace(),
                   "fake_rover_control.gps_navigation_tools":SimpleNamespace()}
        spec = importlib.util.spec_from_file_location("fake_rover_control.mission_navigation_tools",
                   Path(__file__).parent/"hermes_plugin/rover_control/mission_navigation_tools.py")
        self.mod = importlib.util.module_from_spec(spec)
        with patch.dict("sys.modules", modules):
            spec.loader.exec_module(self.mod)
        self.job = self.mod.Executor(OWNER, "mission", "token")
        self.p = dict(mission_id="mission", navigation_owner=OWNER, mission_status="running",
                      current_index=0, current_task=TASK)
        self.events = []
        def step(p, op):
            self.events.append(op)
            if op == "arrived":
                self.p = dict(self.p, current_task=dict(id="arm",type="action"),current_index=1)
        self.job.progress = lambda:self.p
        self.job.step = step
        self.mod.bridge = lambda cmd, **kw: GPS if cmd=="get_navigation_source" else {}

    def test_independent_arrival_then_action(self):
        self.job.leg = Mock(return_value={"state":"arrived"})
        self.job.run()
        self.assertEqual(self.events, ["start", "arrived"])
        self.assertEqual(self.job.doc["state"], "action_required")

    def test_handoff_no_premature_completion(self):
        calls=[]
        def leg(selected, **kw):
            calls.append(selected["source"])
            self.assertEqual(self.events, ["start"])
            return {"state":"handoff_required"} if len(calls)==1 else {"state":"done"}
        self.job.leg = leg
        self.job.run()
        self.assertEqual(calls, ["rtk_gps", "rtabmap"])
        self.assertEqual(self.events, ["start", "arrived"])

    def test_detour_is_not_mission_arrival(self):
        legs=[]
        def leg(selected, **kw):
            legs.append(kw.get("detour",False))
            self.assertEqual(self.events, ["start"])
            return {"state":"stopped","reason":"blocked"} if len(legs)==1 else {"state":"arrived"}
        self.job.leg = leg
        self.job.help = lambda reason, attempt: {"detour":{"lat":45.000001,"lon":-93.},"reason":"observed free space"}
        self.job.run()
        self.assertEqual(legs, [False,True,False])
        self.assertEqual(self.events, ["start","arrived"])

    def test_recovery_exhausted_does_not_advance(self):
        self.job.leg = Mock(return_value={"state":"stopped","reason":"blocked"})
        self.job.help = Mock(return_value={"reason":"retry"})
        self.job.run()
        self.assertEqual(self.job.help.call_count, 2)
        self.assertEqual(self.job.leg.call_count, 3)
        self.assertEqual(self.events, ["start"])
        self.assertEqual(self.job.doc["state"], "recovery_exhausted")

    def test_leg_waits_for_review_and_confirmed_stop(self):
        selected = nav.select(TASK, GPS)
        self.job.preview = Mock(return_value={"plan_id":"plan","plan_sha256":"hash"})
        self.job.dispatch = Mock(return_value={"run_id":"child"})
        self.job.receipt = Mock(side_effect=[{"state":"arrived"},{"state":"arrived"}])
        self.job.stopped = Mock(side_effect=[False,True])
        def grant(*args):
            self.job.dispatch.assert_not_called()
            return self.job.grant_ready.call_count > 1
        self.job.grant_ready = Mock(side_effect=grant)
        with patch.object(self.mod.time, "sleep"):
            receipt = self.job.leg(selected)
        self.assertEqual(receipt["state"], "arrived")
        self.assertEqual(self.job.stopped.call_count, 2)
        self.job.dispatch.assert_called_once()

    def test_pause_before_dispatch_cannot_start_child(self):
        selected = nav.select(TASK, GPS)
        self.job.preview = Mock(return_value={"plan_id":"plan","plan_sha256":"hash"})
        self.job.dispatch = Mock()
        self.job.grant_ready = Mock(return_value=True)
        self.job.progress = Mock(side_effect=[self.p,self.p,nav.MissionChanged("paused")])
        with self.assertRaises(nav.MissionChanged):
            self.job.leg(selected)
        self.job.dispatch.assert_not_called()

    def test_pause_during_leg_stops_and_does_not_commit(self):
        self.job.leg = Mock(side_effect=nav.MissionChanged("paused"))
        self.job.run()
        self.assertEqual(self.events, ["start"])
        self.assertEqual(self.job.doc["state"], "interrupted")


if __name__ == "__main__":
    unittest.main()
