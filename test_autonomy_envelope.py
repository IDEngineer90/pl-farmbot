"""Hardware-free integration of planning, local grant, motion tickets and abort."""

import json
import os
from pathlib import Path
import tempfile
import threading
import time
import unittest
from unittest.mock import patch

from test_task_tools import grid, pose, CFG, tools, ARM_STATE, adv, ops
from rover_control import autonomy_tools as live
from autonomy_envelope import checked_grid, inside_route, review
from phase4_bridge import MotionWindow
from robot_navigation import cell


class AutonomyTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.arm = {"joints": [0] * 6, "ext_axes": [0] * 3}
        self.trace = []
        self.motion = MotionWindow(threading.RLock(), self.halt, self.write)
        self.addCleanup(self.motion.invalidate)
        for p in (
            patch.dict(
                os.environ,
                dict(ROVER_RUNTIME_DIR=tmp.name, ROVER_PROJECT_DIR=tmp.name, ROVER_PHASE4_LIVE="1"),
            ),
            patch.object(adv, "PROJECT", self.root),
            patch.object(ops, "ROOT", self.root),
            patch.object(ARM_STATE, "get", return_value="READY"),
            patch.object(tools._arm, "is_connected", return_value=True),
            patch.object(tools, "_checked_snapshot", return_value=self.arm),
            patch.object(tools, "_bridge_call", side_effect=self.bridge),
        ):
            p.start()
            self.addCleanup(p.stop)
        self.map = grid()
        self.loc = dict(pose(), source="gnss_vo", tracking_ok=True, fix_quality=4)
        self.env = dict(
            verified=True,
            allow_live_dispatch=True,
            reviewed_by="fixture",
            expires_utc="2099-01-01T00:00:00Z",
            map_id="test-map",
            source="gnss_vo",
            max_speed_mps=0.2,
            max_distance_m=3,
            max_duration_s=4,
            stopping_margin_m=0.05,
            min_soc_percent=20,
            max_pose_age_s=0.7,
            drive_speed_mps=0.2,
            precision=False,
            turn_rate_radps=0.5,
            park_joints=[0] * 6,
            park_ext_axes=[0] * 3,
            geofence_m={"min": [0, 0], "max": [2.5, 2.5]},
        )
        for name, doc in [
            ("localization", self.loc),
            ("local_map", self.map),
            ("navigation_config", CFG),
            ("autonomy_envelope", self.env),
            ("localization_config", dict(verified=True, source="gnss_vo", map_id="test-map")),
            ("battery_state", dict(last_reading_ts=time.time(), soc_percent=70)),
        ]:
            self.save(name, doc)
        self.token = ops.acquire("test")["control_token"]
        self.args = dict(goal=dict(x_m=1.05, y_m=0.75, yaw_deg=0), tolerance_m=0.04)
        self.allow = True

    def save(self, name, doc):
        ops.write(self.root / (name + ".json"), doc)

    def halt(self, reason="stop"):
        # Match PL3.7.stop(), which serializes stops and phase4_step writes
        # under the same reentrant serial lock, including watchdog callbacks.
        with self.motion.lock:
            self.motion.invalidate()
            self.trace.append("STOP")

    def write(self, code):
        self.trace.append(code)
        if code == "F":
            self.loc["x_m"] += 0.1
            self.loc["timestamp"] = time.time()
            self.save("localization", self.loc)

    def bridge(self, d):
        cmd = d["cmd"]
        if cmd == "get_status":
            if self.trace and self.trace[-1] == "S":
                self.loc["timestamp"] = time.time()
                self.save("localization", self.loc)
            return dict(
                msg="status",
                last_cmd="S",
                mode="MANUAL",
                precision=False,
                motion_epoch=self.motion.epoch,
                phase4_live=True,
                maintenance_mode=False,
                obstacle_tripped=False,
            )
        if cmd == "check_clearance":
            return {"state": "clear" if self.allow else "blocked"}
        if cmd == "phase4_step":
            with self.motion.lock:
                return self.motion.step(d["ticket"], lambda: self.allow)
        if cmd == "stop":
            self.halt()
            return {"msg": "ack"}
        raise AssertionError(cmd)

    def plan(self, grant=True):
        doc = json.loads(live.platform_goto_pose(self.args))
        self.assertEqual(doc["blockers"], [], doc)
        if grant:
            with patch("builtins.input", return_value="AUTHORIZE"), patch("builtins.print"):
                review(doc["plan_id"], doc["plan_sha256"])
        return dict(
            plan_id=doc["plan_id"], execute=True, operator_confirmed=True, control_token=self.token
        )

    def wait(self, key):
        for _ in range(250):
            r = json.loads(live.robot_get_task_progress({"run_id": key}))
            if r["state"] != "running":
                return r
            time.sleep(0.02)
        self.fail("run did not terminate")

    def test_execute_lifecycle(self):
        args = self.plan()
        self.assertTrue(json.loads(live.robot_auto_approve(args))["approved"])
        response = json.loads(live.platform_goto_pose(args))
        self.assertIn("run_id", response, response)
        result = self.wait(response["run_id"])
        self.assertEqual(result["state"], "done", result)
        self.assertEqual(self.trace, ["F", "F", "F", "S"])
        self.assertAlmostEqual(result["distance_m"], 0.3)
        self.assertIn("error", json.loads(live.platform_goto_pose(args)))

    def test_no_lease_token(self):
        args = self.plan()
        args.pop("control_token")
        self.assertIn("error", json.loads(live.platform_goto_pose(args)))
        self.assertFalse(self.trace)

    def test_no_grant(self):
        self.assertIn("error", json.loads(live.platform_goto_pose(self.plan(False))))
        self.assertFalse(self.trace)

    def test_changed_config(self):
        args = self.plan()
        self.save("navigation_config", dict(CFG, footprint_radius_m=0.18))
        self.assertIn("error", json.loads(live.platform_goto_pose(args)))

    def test_stop_invalidates_review(self):
        args = self.plan()
        self.halt()
        self.assertIn("error", json.loads(live.platform_goto_pose(args)))
        self.assertEqual(self.trace, ["STOP"])

    def test_unparked(self):
        args = self.plan()
        self.arm["joints"][1] = 1
        self.assertIn("error", json.loads(live.platform_goto_pose(args)))

    def test_low_battery(self):
        args = self.plan()
        self.save("battery_state", dict(last_reading_ts=time.time(), soc_percent=20))
        self.assertIn("error", json.loads(live.platform_goto_pose(args)))

    def test_cancel_sticky(self):
        args = self.plan()
        key = json.loads(live.platform_goto_pose(args))["run_id"]
        json.loads(live.robot_cancel_task({"run_id": key}))
        self.assertIn(self.wait(key)["state"], ("cancelled", "stopped"))
        self.assertNotIn("F", self.trace[self.trace.index("STOP") :])

    def test_delayed_ticket_after_stop(self):
        self.save(
            "motion_ticket",
            dict(ticket="late", epoch=self.motion.epoch, code="F", run_id="one",
                 issued=time.monotonic()),
        )
        self.bridge({"cmd": "stop"})
        with self.assertRaisesRegex(ValueError, "expired or unsafe"):
            self.bridge({"cmd": "phase4_step", "ticket": "late"})
        self.assertNotIn("F", self.trace)

    def test_obstacle_stops(self):
        self.allow = False
        key = json.loads(live.platform_goto_pose(self.plan()))["run_id"]
        result = self.wait(key)
        self.assertEqual(result["state"], "stopped")
        self.assertFalse(self.trace)

    def test_intermediate_violation(self):
        safe = checked_grid(self.env, self.map, self.loc, CFG, time.time())
        safe[7, 10] = False
        self.assertFalse(inside_route(safe, self.map, [(0.75, 0.75), (1.35, 0.75)], 3))

    def test_expired_envelope(self):
        self.env["expires_utc"] = "2000-01-01T00:00:00Z"
        with self.assertRaises(ValueError):
            checked_grid(self.env, self.map, self.loc, CFG, time.time())

    def test_margin(self):
        self.env["geofence_m"]["min"][0] = 0.6
        with self.assertRaises(ValueError):
            checked_grid(self.env, self.map, self.loc, CFG, time.time())

    def test_watchdog(self):
        self.save(
            "motion_ticket",
            dict(
                ticket="a", epoch=self.motion.epoch, code="F", run_id="one", issued=time.monotonic()
            ),
        )
        self.motion.step("a", lambda: True)
        old = self.motion.epoch
        self.motion.expire("a")
        self.assertNotEqual(old, self.motion.epoch)
        self.assertEqual(self.trace, ["F", "STOP"])

    def test_lost_worker(self):
        key = "b" * 32
        ops.write(live.run_file(key), dict(state="running", dry_run=False))
        self.assertEqual(self.wait(key)["state"], "stopped")

    def test_dry_run_does_not_consume(self):
        args = self.plan()
        doc = json.loads(live.robot_execute_task({"task_plan_id": args["plan_id"]}))
        self.assertTrue(doc["dry_run"])
        self.assertFalse(self.trace)
        self.assertTrue(ops.load_plan(args["plan_id"]))

    def test_no_live_replay_of_sequence(self):
        t = {
            "node": "retry",
            "child": {
                "node": "sequence",
                "children": [{"node": "skill", "skill": "goto_pose", "parameters": self.args}],
            },
        }
        with self.assertRaises(ValueError):
            live.validate(t)
