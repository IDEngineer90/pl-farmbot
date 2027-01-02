import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import goal_coordinator as gc


GPS = dict(msg="gps", mock=False, verified=False, lat=40.0, lon=-75.0,
           heading_deg=90.0, fix_quality=4, fix_age_s=.5, heading_age_s=.2)
WPS = {"waypoints": [{"lat": 40.0, "lon": -75.0, "radius_m": .25},
                     {"lat": 40.00003, "lon": -75.0, "radius_m": .25}]}
POSE = dict(x_m=1, y_m=2, yaw_deg=0, map_id="testmap", max_speed_mps=.1, tolerance_m=.1)


class FakeBridge:
    def __init__(self, result=None):
        self.result = result if result is not None else GPS
        self.calls = []
    def get(self, cmd):
        self.calls.append(cmd)
        return self.result


class Tests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.root = Path(self.tmp.name)
        self.bridge = FakeBridge()
        self.good_health = lambda: {"faults": [], "battery": {"soc_percent": 80}}
        self.c = gc.Coordinator(self.root / "goals.sqlite3", gc.Sim(), self.root)
    def tearDown(self):
        self.c.close()
        self.tmp.cleanup()
    def observe(self, health=None):
        self.c.backend = gc.Observer(self.bridge, health or self.good_health)
    def advance(self, n=10):
        for _ in range(n):
            if self.c.tick() is None:
                break
    def test_priority_and_simulated_waypoints(self):
        low = self.c.submit("inspect", {}, 9)
        high = self.c.submit("waypoints", WPS, 1)
        self.assertEqual(self.c.tick()["id"], high)
        self.advance()
        self.assertEqual(self.c.get(high)["state"], "simulated")
        self.assertEqual(self.c.get(low)["state"], "simulated")
        self.assertEqual(self.c.get(high)["step"], 3)
        self.assertEqual(len(self.c.get(high)["plan"]["legacy_mission"]["mission"]), 2)
    def test_existing_behavior_tree(self):
        for kind, args in [("goto_pose", POSE), ("find", {"object":"bottle"}),
                            ("pick", {"object":"seedling"}), ("plant", {"object":"seedling"})]:
            gid = self.c.submit(kind, args)
            self.advance()
            g = self.c.get(gid)
            self.assertEqual(g["state"], "simulated")
            self.assertTrue(g["detail"]["task_tree"]["dry_run"])
    def test_invalid_input(self):
        for bad in [{"waypoints":[]}, {"waypoints":[{"lat":99,"lon":0,"radius_m":1}]},
                    {"waypoints":[{"lat":True,"lon":0,"radius_m":1}]},
                    {"waypoints":[{"lat":0,"lon":0,"radius_m":float("nan")}]}]:
            with self.assertRaises(ValueError):
                self.c.submit("waypoints", bad)
        with self.assertRaises(ValueError):
            self.c.submit("goto_pose", {**POSE,"max_speed_mps":99})
        with self.assertRaises(ValueError):
            self.c.submit("pick", {"object":"", "command":"F"})
        with self.assertRaises(ValueError):
            gc.Bridge().get("drive")
    def test_sim_failure_and_recovery(self):
        self.c.backend = gc.Sim("gps_waypoint")
        gid = self.c.submit("waypoints", WPS)
        self.advance()
        self.assertEqual(self.c.get(gid)["state"], "blocked")
        self.assertEqual(self.c.get(gid)["step"], 1)
        self.assertEqual(self.c.status()["improvements"][0]["report"]["deployed"], False)
        self.c.backend = gc.Sim()
        self.c.retry(gid)
        self.advance()
        self.assertEqual(self.c.get(gid)["state"], "simulated")
    def test_repeated_failure_deduplicated(self):
        self.c.backend = gc.Sim("gps_waypoint")
        for _ in range(2):
            self.c.submit("waypoints", WPS)
            self.advance()
        self.assertEqual(self.c.status()["improvements"][0]["occurrences"], 2)
    def test_resume_after_process_restart(self):
        gid = self.c.submit("waypoints", WPS)
        self.c.tick()
        self.c.close()
        self.c = gc.Coordinator(self.root / "goals.sqlite3", gc.Sim(), self.root)
        self.advance()
        self.assertEqual(self.c.get(gid)["state"], "simulated")
    def test_unknown_inflight_never_replayed(self):
        gid = self.c.submit("waypoints", WPS)
        with self.c.db:
            self.c.update(gid, "inflight", {})
        self.assertIsNone(self.c.tick())
        self.assertEqual(self.c.get(gid)["state"], "interrupted")
        self.assertEqual(self.c.get(gid)["step"], 0)
    def test_sim_and_observe_separation(self):
        gid = self.c.submit("waypoints", WPS)
        self.observe()
        self.assertIsNone(self.c.tick())
        self.assertEqual(self.c.get(gid)["state"], "queued")
    def test_live_gps_unverified_and_awaits_tracker_staging(self):
        self.observe()
        gid = self.c.submit("waypoints", WPS)
        result = self.c.tick()
        self.assertFalse(result["detail"]["navigation_authorized"])
        self.assertFalse(result["detail"]["raw_gps"]["verified"])
        self.advance()
        self.assertEqual(self.c.get(gid)["state"], "awaiting_rtk")
        self.assertFalse(self.c.get(gid)["detail"]["execution_authorized"])
        self.assertEqual(self.bridge.calls, ["get_gps"])
    def test_fresh_gps_check_and_retry_stale(self):
        self.observe()
        gid = self.c.submit("gps_check", {})
        self.c.tick()
        self.assertEqual(self.c.get(gid)["state"], "observed")
        self.bridge.result = dict(GPS, fix_age_s=3)
        gid = self.c.submit("gps_check", {})
        self.assertEqual(self.c.tick()["state"], "running")
        self.assertEqual(self.c.tick()["state"], "blocked")
        self.assertIsNone(self.c.tick())
        self.assertEqual(len(self.bridge.calls), 3)
    def test_health_hold(self):
        self.observe(lambda: {"faults":["battery", "platform"]})
        gid = self.c.submit("goto_pose", POSE)
        self.advance()
        self.assertEqual(self.c.get(gid)["detail"]["code"], "SUPERVISOR_HOLD")
    def test_pick_live_not_commissioned(self):
        self.observe()
        gid = self.c.submit("pick", {"object":"seedling"})
        self.advance()
        self.assertEqual(self.c.get(gid)["detail"]["code"], "SKILL_UNCOMMISSIONED")
    def test_cancel_before_dispatch(self):
        gid = self.c.submit("waypoints", WPS)
        self.c.cancel(gid)
        self.assertIsNone(self.c.tick())
        self.assertEqual(self.c.get(gid)["state"], "cancelled")
    def test_periodic_read_only(self):
        self.observe()
        ids = self.c.periodic(30)
        self.assertEqual({self.c.get(g)["kind"] for g in ids}, {"inspect", "gps_check"})
        self.assertEqual(self.c.periodic(30), [])
        self.advance()
        self.assertEqual({self.c.get(g)["state"] for g in ids}, {"observed"})
    def external(self, *, dry=False, other=False, map_id="testmap", state="running"):
        self.observe()
        gid = self.c.submit("goto_pose", POSE)
        self.advance()
        g = self.c.get(gid)
        self.assertEqual(g["state"], "awaiting_executor")
        rid = "a"*32
        for dirname in ("task_history", "task_runs"):
            (self.root / dirname).mkdir(exist_ok=True)
        h = dict(kind="phase4_task", goal="other" if other else g["plan"]["title"],
                 tree=g["plan"]["tree"], preview_maps=[map_id], plan_id="b"*32)
        r = dict(run_id=rid, task_plan_id=h["plan_id"], dry_run=dry, state=state)
        (self.root/"task_history"/(rid+".json")).write_text(json.dumps(h))
        path = self.root/"task_runs"/(rid+".json")
        path.write_text(json.dumps(r))
        return gid, rid, r, path
    def test_external_completion(self):
        gid, rid, r, path = self.external()
        self.assertEqual(self.c.attach(gid, rid)["state"], "tracking_executor")
        with self.assertRaises(ValueError):
            self.c.cancel(gid)
        r["state"] = "done"
        path.write_text(json.dumps(r))
        self.assertEqual(self.c.poll(gid)["state"], "completed")
    def test_external_dry_run_rejected(self):
        gid, rid, _, _ = self.external(dry=True)
        with self.assertRaises(ValueError):
            self.c.attach(gid, rid)
    def test_wrong_external_goal_rejected(self):
        gid, rid, _, _ = self.external(other=True)
        with self.assertRaises(ValueError):
            self.c.attach(gid, rid)
    def test_wrong_map_rejected(self):
        gid, rid, _, _ = self.external(map_id="wrong")
        with self.assertRaises(ValueError):
            self.c.attach(gid, rid)
    def test_external_failure_does_not_retry(self):
        gid, rid, _, _ = self.external(state="stopped")
        self.assertEqual(self.c.attach(gid, rid)["state"], "blocked")
        with self.assertRaises(ValueError):
            self.c.retry(gid)
    def test_external_missing_evidence_is_unknown(self):
        gid, rid, _, path = self.external()
        self.c.attach(gid, rid)
        path.unlink()
        self.assertTrue(self.c.poll(gid)["detail"]["outcome_unknown"])
        self.assertEqual(self.c.get(gid)["state"], "tracking_executor")


if __name__ == "__main__":
    unittest.main()
