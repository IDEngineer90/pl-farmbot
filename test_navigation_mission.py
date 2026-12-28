"""End-to-end autonomous exploration through real task, grant and ticket code, fake sensors."""

import json
import math
from pathlib import Path
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import test_autonomy_envelope as fixture
from test_task_tools import ops, tools, register
from mapping.frame_feed import native_clear
from rover_control import autonomy_tools as live


class Continuous(unittest.TestCase):
    def setUp(self):
        f = self.f = fixture.AutonomyTests("test_execute_lifecycle")
        f.setUp()
        self.addCleanup(f.doCleanups)
        self.feed = SimpleNamespace(rgbd_serial="synthetic", session="c" * 32, directory=f.root)
        (f.root / "capture.enabled").write_text("a" * 32)
        f.env.update(
            source="rtabmap",
            max_distance_m=8,
            max_duration_s=15,
            allow_continuous_navigation=True,
            geofence_m={"min": [0, 0], "max": [5, 3]},
        )
        f.save("autonomy_envelope", f.env)
        f.save(
            "localization_config",
            dict(
                source="rtabmap",
                adapter="native",
                verified=True,
                map_id="test-map",
                sweep=dict(
                    verified=True,
                    front_m=0.08,
                    rear_m=0.08,
                    half_width_m=0.05,
                    height_m=0.2,
                    margin_m=0.12,
                    floor_tolerance_m=0.01,
                ),
            ),
        )
        f.save(
            "exploration_energy",
            dict(verified=True, capacity_wh=100, wh_per_m=1, overhead_wh=1, safety_factor=1.1),
        )
        f.map.update(cells=[[0] * 50 for _ in range(30)])
        f.loc.update(mode="localize", distance_travelled_m=0, odom_xy_m=[0, 0])
        self.seq = 0
        self.freeze = False
        self.fake_progress = False
        self.states = dict(F="clear", L="unknown", R="unknown")
        self.on_command = lambda code: None
        self.last = "S"
        self.publish()
        f.motion.write = self.write
        tools._bridge_call.side_effect = self.bridge
        self.args = dict(max_viewpoints=2, range_m=0.65)

    def publish(self):
        f = self.f
        now = time.time()
        self.seq += 1
        common = dict(
            source="rtabmap",
            native_session="a" * 32,
            camera_session=self.feed.session,
            timestamp=now,
            fix_timestamp=now,
            grid_timestamp=now,
            sequence=self.seq,
        )
        f.loc.update(common)
        f.map.update(common)
        f.save("local_map", f.map)
        f.save("localization", f.loc)
        f.save("depth_sweep", dict(**common, states=self.states))
        f.save("mapping_status", f.loc)

    def write(self, code):
        self.last = code
        f = self.f
        f.trace.append(code)
        if code == "F":
            t = math.radians(f.loc["yaw_deg"])
            for i, k in enumerate(("x_m", "y_m")):
                d = 0.1 * (math.cos(t) if i == 0 else math.sin(t))
                f.loc[k] += d
                if not self.fake_progress:
                    f.loc["odom_xy_m"][i] += d
            if not self.fake_progress:
                f.loc["distance_travelled_m"] += 0.1
        if code in ("L", "R"):
            f.loc["yaw_deg"] += 15 if code == "L" else -15
        self.on_command(code)
        if not self.freeze:
            self.publish()

    def bridge(self, doc):
        f = self.f
        if doc["cmd"] == "phase4_step":
            with f.motion.lock:
                return f.motion.step(
                    doc["ticket"],
                    lambda: f.allow,
                    lambda ticket: native_clear(ticket, self.feed, f.root),
                )
        if doc["cmd"] == "get_status":
            if not self.freeze and self.last == "S":
                self.publish()
            return dict(
                msg="status",
                last_cmd=self.last,
                mode="MANUAL",
                native_rgbd=True,
                precision=False,
                motion_epoch=f.motion.epoch,
                phase4_live=True,
                maintenance_mode=False,
                obstacle_tripped=False,
            )
        return f.bridge(doc)

    def plan(self):
        p = json.loads(live.robot_plan_continuous_exploration(self.args))
        self.assertIn("task_plan_id", p, p)
        return p

    def grant(self, plan, phrase="AUTHORIZE SURVEY"):
        with patch("builtins.input", return_value=phrase), patch("builtins.print"):
            fixture.review(plan["task_plan_id"], plan["plan_sha256"])

    def execute(self, p):
        return json.loads(
            live.robot_execute_task(
                dict(
                    task_plan_id=p["task_plan_id"],
                    operator_confirmed=True,
                    control_token=self.f.token,
                    dry_run=False,
                )
            )
        )

    def start(self):
        p = self.plan()
        self.grant(p)
        result = self.execute(p)
        self.assertIn("run_id", result, result)
        return result["run_id"]

    def test_one_review_two_verified_views(self):
        run = self.start()
        result = self.f.wait(run)
        self.assertEqual(result["state"], "done", result)
        self.assertFalse(result["mission"]["review_unmapped_area"])
        visits = result["mission"]["visits"]
        self.assertEqual(len(visits), 2)
        self.assertGreater(visits[1]["sequence"], visits[0]["sequence"])
        self.assertGreater(visits[1]["pose"]["x_m"], visits[0]["pose"]["x_m"])
        self.assertAlmostEqual(result["distance_m"], 1.2)
        self.assertEqual(self.f.trace, (["F"] * 6 + ["S"]) * 2)
        self.assertFalse(list((ops.ROOT / "task_grants").glob("*.json")))
        self.assertIn("error", self.execute(dict(task_plan_id=result["task_plan_id"])))

    def test_dynamic_frontier(self):
        self.f.map["cells"] = [[0] * 17 + [-1] * 33 for _ in range(30)]
        self.publish()
        p = self.plan()
        self.assertEqual(p["first_view"]["kind"], "frontier")
        self.assertLess(p["first_view"]["goal"]["x_m"], 1.4)

        def reveal(code):
            if code == "S":
                self.f.map["cells"] = [[0] * 23 + [-1] * 27 for _ in range(30)]

        self.on_command = reveal
        self.grant(p)
        result = self.f.wait(self.execute(p)["run_id"])
        self.assertEqual(result["state"], "done", result)
        self.assertEqual(result["mission"]["mapping_mode"], "localize")
        self.assertTrue(result["mission"]["review_unmapped_area"])
        _, b = result["mission"]["visits"]
        self.assertGreater(b["coverage"]["known_m2"], 5.1)
        self.assertEqual(b["kind"], "frontier")
        self.assertGreater(b["goal"]["x_m"], 1.4)

    def corner(self):
        self.args["mode"] = "frontier"
        self.f.map["cells"] = [[0] * 17 + [-1] * 33 for _ in range(30)]
        self.publish()

        def reveal(code):
            if code == "S":
                self.f.map["cells"] = [[0] * 50 for _ in range(17)] + [[-1] * 50 for _ in range(13)]

        self.on_command = reveal
        return self.f.wait(self.start())

    def test_turn_with_observed_sweep(self):
        self.states.update(L="clear", R="clear")
        result = self.corner()
        self.assertEqual(result["state"], "done", result)
        self.assertIn("L", self.f.trace)
        self.assertGreater(self.f.loc["y_m"], 1.2)
        self.assertEqual(self.f.trace[-1], "S")

    def test_blind_corner_ends_without_turn(self):
        result = self.corner()
        self.assertEqual(result["state"], "stopped", result)
        self.assertNotIn("L", self.f.trace)
        self.assertEqual(len(result["mission"]["visits"]), 1)
        self.assertIn("unobserved", result["reason"])

    def test_blocked_depth_stops_moving_rover(self):
        self.on_command = lambda code: self.states.update(F="blocked")
        result = self.f.wait(self.start())
        self.assertEqual(result["state"], "stopped", result)
        self.assertEqual(self.f.trace, ["F", "S"])
        self.assertIn("unobserved", result["reason"])

    def test_lost_home_path_prevents_further_motion(self):
        def block(code):
            if self.f.trace.count("F") == 1:
                self.f.map["cells"][7][3] = 1

        self.on_command = block
        result = self.f.wait(self.start())
        self.assertEqual(result["state"], "stopped", result)
        self.assertEqual(self.f.trace, ["F", "STOP"])

    def test_approval_cannot_be_used_after_energy_change(self):
        p = self.plan()
        self.grant(p)
        self.f.save(
            "exploration_energy",
            dict(verified=True, capacity_wh=600, wh_per_m=1, overhead_wh=1, safety_factor=1.1),
        )
        self.assertIn("energy calibration changed", self.execute(p)["error"])
        self.assertFalse(self.f.trace)

    def test_distance_reserve_includes_route_back(self):
        self.f.env.update(max_distance_m=0.8)
        self.f.save("autonomy_envelope", self.f.env)
        self.assertIn("error", json.loads(live.robot_plan_continuous_exploration(self.args)))
        self.assertFalse(self.f.trace)

    def test_missing_energy_model(self):
        self.f.save("exploration_energy", {})
        self.assertIn("error", json.loads(live.robot_plan_continuous_exploration(self.args)))
        self.assertFalse(self.f.trace)

    def test_no_motion_after_pose_jump_since_preview(self):
        p = self.plan()
        self.grant(p)
        self.f.loc["x_m"] += 0.2
        self.publish()
        self.assertIn("error", self.execute(p))
        self.assertFalse(self.f.trace)

    def test_reject_stale_native_fix(self):
        self.f.save("localization", dict(self.f.loc, fix_timestamp=time.time() - 3))
        self.assertIn("error", json.loads(live.robot_plan_continuous_exploration(self.args)))
        self.assertFalse(self.f.trace)

    def test_dry_run_and_separate_approval(self):
        p = self.plan()
        dry = json.loads(live.robot_execute_task(dict(task_plan_id=p["task_plan_id"])))
        self.assertTrue(dry["dry_run"])
        self.assertFalse(dry["mission"]["visits"])
        with self.assertRaises(SystemExit):
            self.grant(p, "AUTHORIZE")
        self.assertIn("error", self.execute(p))
        self.assertFalse(self.f.trace)

    def test_opt_in_required(self):
        p = self.plan()
        self.f.env["allow_continuous_navigation"] = False
        self.f.save("autonomy_envelope", self.f.env)
        with self.assertRaises(ValueError):
            self.grant(p)
        self.assertIn("error", self.execute(p))
        self.assertFalse(self.f.trace)

    def test_no_reuse_of_unchanged_pose(self):
        self.on_command = lambda code: setattr(self, "freeze", True)
        result = self.f.wait(self.start())
        self.assertEqual(result["state"], "stopped", result)
        self.assertEqual(self.f.trace.count("F"), 1)
        self.assertIn("STOP", self.f.trace)

    def test_false_progress_not_counted(self):
        self.fake_progress = True
        result = self.f.wait(self.start())
        self.assertEqual(result["state"], "stopped", result)
        self.assertIn("odometry", result["reason"])
        self.assertFalse(result["mission"]["visits"])

    def test_unknown_sweep_blocks_before_command(self):
        self.states["F"] = "unknown"
        self.publish()
        result = self.f.wait(self.start())
        self.assertEqual(result["state"], "stopped", result)
        self.assertNotIn("F", self.f.trace)

    def test_camera_change_interrupts(self):
        self.on_command = lambda code: setattr(self.feed, "session", "d" * 32)
        result = self.f.wait(self.start())
        self.assertEqual(result["state"], "stopped", result)
        self.assertEqual(self.f.trace, ["F", "STOP"])

    def test_battery_loss_between_legs(self):
        def drop(code):
            if code == "S":
                self.f.save("battery_state", dict(last_reading_ts=time.time(), soc_percent=19))

        self.on_command = drop
        result = self.f.wait(self.start())
        self.assertEqual(result["state"], "stopped", result)
        self.assertEqual(self.f.trace[-1], "S")
        self.assertEqual(self.f.trace.count("S"), 1)

    def test_cancel_does_not_select_next_goal(self):
        key = self.start()
        before = self.f.trace.count("F")
        self.assertTrue(json.loads(live.robot_cancel_task(dict(run_id=key)))["cancel_requested"])
        self.assertEqual(self.f.wait(key)["state"], "cancelled")
        self.assertLessEqual(self.f.trace.count("F"), before + 1)
        self.assertIn("STOP", self.f.trace)

    def test_invalid_params_and_generic_skill_refused(self):
        for args in ({"max_viewpoints": True}, {"range_m": 8}, {"mode": "wild"}, {"execute": True}):
            self.assertIn("error", json.loads(live.robot_plan_continuous_exploration(args)))
        tree = dict(node="skill", skill="autonomous_navigation", parameters={})
        self.assertIn("error", json.loads(live.robot_plan_task(dict(goal="bypass", tree=tree))))
        self.assertFalse(self.f.trace)

    def test_no_frontiers_no_motion(self):
        self.assertIn(
            "error", json.loads(live.robot_plan_continuous_exploration({"mode": "frontier"}))
        )
        self.assertFalse(self.f.trace)

    def test_readiness_and_manifest(self):
        handlers = {}
        register(
            SimpleNamespace(register_tool=lambda **kw: handlers.update({kw["name"]: kw["handler"]}))
        )
        manifest = Path(live.__file__).with_name("plugin.yaml").read_text()
        for name in ("robot_plan_continuous_exploration", "robot_navigation_readiness"):
            self.assertIn("  - " + name + "\n", manifest)
            self.assertIn(name, handlers)
        result = json.loads(handlers["robot_navigation_readiness"]({}))
        self.assertFalse(result["execution_allowed"])
        self.assertEqual(result["sweep"]["F"], "clear")
        self.assertNotEqual(result["sweep"]["L"], "clear")
        self.assertFalse(self.f.trace)
