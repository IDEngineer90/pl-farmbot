"""Survey integration with the fake Phase 4 bridge and simulated base."""

import json
import time
import unittest
from unittest.mock import Mock, patch

import exploration as ex
import test_autonomy_envelope as env
from test_task_tools import ops
from mapping.frontiers import rank
from rover_control import survey_schemas as plugin
from rover_control.survey_schemas import validate


class Survey(unittest.TestCase):
    def setUp(self):
        self.f = f = env.AutonomyTests("test_execute_lifecycle")
        f.setUp()
        self.addCleanup(f.doCleanups)
        f.map["cells"] = [[0] * 17 + [-1] * 8 for i in range(25)]
        f.save("local_map", f.map)
        self.bridge = Mock(return_value=dict(fresh=True, msg="ack"))
        self.key = ex.call(
            "robot_start_exploration", {"continuous": False}, ops, f.root, rank, self.bridge
        )["exploration_id"]
        self.path = ex.session_path(ops, self.key)

    def tool(self, op, **kw):
        args = dict(exploration_id=self.key, **kw)
        name = "robot_" + op
        validate(args, plugin.TOOLS[name]["parameters"])
        return ex.call(name, args, ops, self.f.root, rank, self.bridge)

    def test_loop_avoidance(self):
        goals = []
        for i in range(2):
            target = self.tool("select_exploration_target")
            self.assertFalse(target["returning"])
            goal = target["goal"]
            goals.append(goal)
            s = ops.read(self.path)
            s["history"].append(ex.xyz(goal))
            ops.write(self.path, s)
            self.f.loc.update(goal)
            self.f.save("localization", self.f.loc)
        self.assertNotEqual(goals[0], goals[1])
        self.assertFalse(any(v["goal"] in goals for v in self.tool("find_frontiers")["candidates"]))
        self.assertTrue(self.tool("return_home")["returning"])
        self.assertEqual(self.f.trace, [])

    def test_revocation(self):
        target = self.tool("select_exploration_target")
        plan = env.live.propose(**target["robot_plan_task"])
        stored = ops.load_plan(plan["plan_id"])
        self.assertTrue(ex.check_leg(ops, stored))
        self.tool("pause_exploration")
        self.tool("resume_exploration")
        with self.assertRaises(ValueError):
            ex.check_leg(ops, stored)
        self.tool("cancel_exploration")
        with self.assertRaises(ValueError):
            self.tool("resume_exploration")
        self.bridge.assert_not_called()

    def test_stop_active_leg(self):
        run = "a" * 32
        s = ops.read(self.path)
        s["run_id"] = run
        ops.write(self.path, s)
        ops.write(ops.ROOT / "active_task_run.json", dict(run_id=run))
        result = self.tool("pause_exploration")
        self.assertEqual(result["state"], "paused")
        self.assertTrue(ops.read(ops.plan_path(run, "task_cancels"))["cancelled"])
        self.bridge.assert_called_once_with("stop")
        with self.assertRaises(ValueError):
            self.tool("resume_exploration")

    def test_planner_includes_stopping_margin(self):
        candidates = self.tool("find_frontiers")["candidates"]
        self.assertTrue(candidates)
        for c in candidates:
            self.assertLess(c["goal"]["x_m"], 1.3)

    def test_missing_map(self):
        self.f.save("local_map", dict(self.f.map, map_id="new"))
        with self.assertRaises(ValueError):
            self.tool("find_frontiers")
        self.assertEqual(self.tool("pause_exploration")["state"], "paused")
        self.assertEqual(self.tool("get_exploration_status")["state"], "paused")

    def test_same_name_inventory(self):
        point = dict(latitude=36, longitude=-85, accuracy_m=0.5)
        for lat in [36.002, 36.0001, 36.000101]:
            self.tool(
                "record_discovery",
                object="seedling tray",
                gps=dict(point, latitude=lat),
                quantity=2,
            )
        doc = self.tool("get_exploration_report", object="Seedling Tray", near_gps=point)
        self.assertEqual(len(doc["matches"]), 3)
        self.assertAlmostEqual(doc["matches"][0]["distance_m"], 11.12, places=1)
        self.assertTrue(doc["ambiguous"])
        self.assertFalse(doc["matches"][0]["verified"])
        self.assertFalse(self.tool("scan_surroundings")["arm_moved"])
        self.assertEqual(self.tool("get_map_coverage")["known_percent"], 68)

    def simulate(self, energy):
        f = self.f
        if energy:
            f.save(
                "exploration_energy",
                dict(verified=True, capacity_wh=300, wh_per_m=1, overhead_wh=1, safety_factor=2),
            )
        self.assertEqual(self.tool("estimate_return_energy")["available"], energy)
        with patch(__name__ + ".rank", return_value=[dict(cell=[12, 7], yaw_deg=0)]):
            target = self.tool("select_exploration_target")
        doc = env.live.propose(**target["robot_plan_task"])
        args = dict(
            task_plan_id=doc["plan_id"],
            dry_run=False,
            control_token=f.token,
            operator_confirmed=True,
        )
        with patch("builtins.input", return_value="AUTHORIZE"), patch("builtins.print"):
            env.review(doc["plan_id"], doc["plan_sha256"])
        reply = json.loads(env.live.robot_execute_task(args))
        self.assertIn("run_id", reply, reply)
        f.wait(reply["run_id"])
        for _ in range(100):
            if not ops.read(self.path)["run_id"]:
                break
            time.sleep(0.01)
        s = self.tool("get_exploration_report")
        if s["continuous"] and energy:
            self.assertNotEqual(s["pending"]["tree"], target["robot_plan_task"]["tree"])
        else:
            self.assertIsNone(s["pending"])
        self.assertIsNone(s["run_id"])
        return s

    def test_verified_budget(self):
        s = self.simulate(True)
        self.assertEqual(s["legs"][0]["state"], "done", s)
        self.assertEqual(s["visits"], 2)
        self.assertGreater(s["travel_m"], 0.3)

    def test_no_energy_no_drive(self):
        s = self.simulate(False)
        self.assertEqual(s["state"], "paused")
        self.assertNotIn("F", self.f.trace)
        self.assertIn("energy", s["legs"][0]["reason"])

    def test_no_route_home(self):
        self.f.map["cells"] = [[0] * 10 + [1] + [0] * 14 for _ in range(25)]
        self.f.save("local_map", self.f.map)
        self.f.save("localization", dict(self.f.loc, x_m=1.65))
        with self.assertRaises(ValueError):
            self.tool("return_home")

    def test_next_preview_after_authorized_leg_only(self):
        state = ops.read(self.path)
        state["continuous"] = True
        ops.write(self.path, state)
        report = self.simulate(True)
        self.assertEqual(report["completed_legs"], 1)
        self.assertEqual(report["state"], "planning", report)
        self.assertIsNone(report["run_id"])
        self.assertIsNotNone(report["pending"]["robot_plan_task"])
        self.assertEqual(self.f.trace[-1], "S")
        self.assertFalse(list((ops.ROOT / "task_grants").glob("*.json")))

    def test_plugin_survey(self):
        start = json.loads(env.live.robot_start_exploration({}))
        self.assertIn("exploration_id", start, start)
        self.assertTrue(start["continuous"])
        self.assertTrue(start["pending"])
        self.assertEqual(self.f.trace, [])
        status = json.loads(
            env.live.robot_get_exploration_status({"exploration_id": start["exploration_id"]})
        )
        self.assertEqual(start, status)
        self.assertIn(
            "error", json.loads(env.live.robot_start_exploration({"continuous": "false"}))
        )
