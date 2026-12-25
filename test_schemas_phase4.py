"""Plugin discovery plus regression tests for the real adapter math."""

from pathlib import Path
import json
import tempfile
from unittest.mock import patch
import time
import unittest
import numpy as np

from test_task_tools import fixture, register
from test_task_tree import TreeDeps, leaf
from task_tree import TaskTreeExecutor, RUNNING, STOPPED
from test_gnss_vo_fusion import init, fused, east_point
from arm_ik import ArmModel
from ar4_pose_math import rotation_from_pose, euler_from_rotation
from d435_vo import D435Vo, body_delta
from localization_producer import rtab_snapshot
from mapping.frame_feed import encode_scan


class Registration(unittest.TestCase):
    def test_handlers(self):
        found = {}

        class Context:
            def register_tool(self, **tool):
                found[tool["name"]] = tool

        register(Context())
        manifest = (
            Path(__file__).parent / "hermes_plugin" / "rover_control" / "plugin.yaml"
        ).read_text()
        names = (
            "robot_localize robot_get_world_state platform_goto_pose robot_plan_task "
            "robot_execute_task robot_get_task_progress robot_cancel_task robot_auto_approve "
            "arm_solve_ik arm_move_cartesian_line arm_get_camera_pose"
        ).split()
        for name in names:
            self.assertIn("  - " + name + "\n", manifest)
            self.assertTrue(callable(found[name]["handler"]))
            spec = found[name]["schema"]["parameters"]
            self.assertFalse(spec["additionalProperties"])
            self.assertLessEqual(set(spec["required"]), spec["properties"].keys())

    def test_camera_pose_registered_handler_read_only(self):
        from rover_control import tools, operator_store as ops
        from arm_camera_pose import LEVEL_OPTICAL_TO_BODY

        found = {}
        class Context:
            def register_tool(self, **tool):
                found[tool["name"]] = tool

        register(Context())
        snap = {"joints": [0]*6, "ext_axes": [0]*3,
                "pose": [100, 0, 200, 0, 0, 0],
                "config_sha256": "a"*64, "stop_generation": 0, "calibration": 1}
        status = {"msg": "status", "mode": "MANUAL", "last_cmd": "S",
                  "drive_pending": False, "metric_active": False,
                  "maintenance_mode": False, "camera_serial": "wrist",
                  "motion_epoch": "test"}
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            runtime = root / ".robot_runtime"
            positions = runtime / "positions"
            positions.mkdir(parents=True)
            records = {
                positions / "navigation_park.json": {
                    "name": "navigation_park", "snapshot": snap},
                root / "autonomy_envelope.json": {
                    "park_joints": snap["joints"], "park_ext_axes": snap["ext_axes"]},
                root / "localization_config.json": {
                    "verified": False, "camera_serial": "wrist",
                    "R_body_camera": LEVEL_OPTICAL_TO_BODY.tolist(),
                    "t_body_camera_m": [.4, 0, .7]},
            }
            for path, record in records.items():
                path.write_text(json.dumps(record))
            originals = {p: p.read_bytes() for p in records}
            with (patch.object(tools, "_PROJECT_DIR", str(root)),
                  patch.object(ops, "ROOT", runtime),
                  patch.object(tools, "_checked_snapshot", return_value=snap) as read,
                  patch.object(tools, "_bridge_call", return_value=status) as bridge):
                result = json.loads(found["arm_get_camera_pose"]["handler"]({}))
            self.assertEqual(result["method"], "parked_reference")
            self.assertFalse(result["movement_authorized"])
            self.assertEqual(read.call_count, 2)
            self.assertEqual([c.args[0] for c in bridge.call_args_list],
                             [{"cmd": "get_status"}, {"cmd": "get_status"}])
            self.assertEqual({p: p.read_bytes() for p in records}, originals)

    def test_dropping_guard_interrupts(self):
        deps = TreeDeps(results={"goto_pose": [RUNNING]}, conditions={"battery_ok": True})
        ex = TaskTreeExecutor(
            deps,
            {
                "node": "sequence",
                "children": [
                    {"node": "condition", "check": "battery_ok"},
                    leaf("goto_pose"),
                    leaf("pick_object"),
                ],
            },
        )
        ex.start()
        self.assertEqual(ex.tick(), RUNNING)
        deps.conditions["battery_ok"] = False
        self.assertEqual(ex.tick(), STOPPED)
        self.assertEqual(len(deps.calls), 1)
        self.assertEqual(deps.interrupts, 1)


class Localization(unittest.TestCase):
    def test_rejected_heading_expires(self):
        f = init(fused())
        for i in range(1, 21):
            ts = 1000.0 + i * 0.1
            f.add_heading(0, True, ts)
            f.add_gnss(*east_point(0), 4, ts)
        self.assertEqual(f.contract(ts)["reason"], "heading_stale")
        self.assertEqual(f.contract(ts)["heading_age_s"], 2)

    def test_rejected_position(self):
        f = init(fused())
        f.add_gnss(*east_point(50), 4, 1000.01)
        self.assertFalse(f.contract(1000.01)["verified"])

    def test_duplicate_frames(self):
        f = init(fused())
        f.add_vo(0.1, 0, 0, 1000.01)
        f.add_vo(0.1, 0, 0, 1000.01)
        self.assertAlmostEqual(f.contract(1000.01)["x_m"], 0.1)

    def test_inverse_transform(self):
        mount = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])
        t, yaw = body_delta(np.eye(3), np.array([-0.1, 0.0, 0.0]), mount, np.zeros(3))
        np.testing.assert_allclose(t, [0, -0.1, 0])
        self.assertEqual(yaw, 0.0)

    def test_offset_camera_pure_turn(self):
        R = rotation_from_pose(0, 0, -10)
        offset = np.array([0.7, 0.1, 0.2])
        translation, angle = body_delta(R, R @ offset - offset, np.eye(3), offset)
        np.testing.assert_allclose(translation, 0, atol=1e-10)
        self.assertAlmostEqual(np.degrees(angle), 10.0)

    def test_optical_flow(self):
        try:
            import cv2
        except ImportError:
            self.skipTest("optional opencv required")
        rng = np.random.default_rng(17)
        image = rng.integers(0, 256, (240, 320), dtype=np.uint8)
        depth = np.full(image.shape, 1000, dtype=np.uint16)
        vo = D435Vo([200, 200, 160, 120], 0.001, np.eye(3), np.zeros(3))
        self.assertFalse(vo.step(image, depth, 1.0)["tracking_ok"])
        r = vo.step(np.roll(image, -3, axis=1), depth, 1.1)
        self.assertTrue(r["tracking_ok"])
        self.assertAlmostEqual(r["dx"], 0.015, delta=0.002)
        self.assertFalse(vo.step(image, depth, 1.1)["tracking_ok"])

    def test_depth_only_blank(self):
        try:
            import cv2
        except ImportError:
            self.skipTest("optional opencv required")
        vo = D435Vo([100, 100, 50, 50], 0.001, np.eye(3), np.zeros(3))
        for t in (1.0, 1.1):
            self.assertFalse(vo.step(None, np.zeros((100, 100)), t)["tracking_ok"])

    def test_rtab(self):
        cfg = dict(
            source="rtabmap",
            frame="map",
            base_frame="base",
            map_id="building",
            verified=True,
            position_error_m=0.04,
        )
        args = [cfg, 10.0, "map", 0.1, 2, 2, [0, 0], [0, 20, 100, -1], [1.0, 2.0, 30.0]]
        data, pose = rtab_snapshot(*args, 10.2)
        self.assertEqual(data["cells"], [[0, -1], [1, -1]])
        self.assertEqual(data["timestamp"], pose["timestamp"])
        self.assertEqual(data["map_id"], pose["map_id"])
        with self.assertRaises(ValueError):
            rtab_snapshot(*args, 12.0)
        cfg["verified"] = False
        self.assertFalse(rtab_snapshot(*args, 10.0)[1]["verified"])

    def test_native_scan(self):
        payload = encode_scan("a" * 32, 1, 10, np.tile([0.1, 0.2, 1.0], (124, 1)))
        header, xyz = payload.split(b"\n", 1)
        self.assertIn(b"PLSCAN1", header)
        np.testing.assert_allclose(np.frombuffer(xyz, dtype="<f4")[:3], [1.0, -0.1, -0.2])


class Kinematics(unittest.TestCase):
    def setUp(self):
        _, self.geo, _, self.raw = fixture()
        self.geo["dh"] = [
            [20, 100, 90, 0, 1],
            [180, 0, 0, 0, 1],
            [70, 0, 90, 0, 1],
            [0, 120, -90, 0, 1],
            [0, 0, 90, 0, 1],
            [0, 60, 0, 0, 1],
        ]
        self.model = ArmModel(self.geo, self.raw)
        self.q = [12.0, 30.0, -20.0, 15.0, 30.0, 5.0]
        self.t = self.model.forward(self.q)

    def test_roundtrip(self):
        sol = self.model.solve(
            self.t[:3, 3].tolist(),
            list(map(float, euler_from_rotation(self.t[:3, :3]))),
            [11.0, 27.0, -23.0, 15.0, 30.0, 5.0],
        )
        self.assertTrue(sol["solutions"])
        self.assertLessEqual(sol["solutions"][0]["residual_mm"], 0.5)

    def test_line(self):
        end = self.t[:3, 3] - [12, 0, 0]
        path = self.model.line(self.q, end.tolist())
        self.assertEqual(len(path), 2)
        np.testing.assert_allclose(self.model.forward(path[-1])[:3, 3], end, atol=0.1)

    def test_missing_geometry(self):
        self.geo["verified"] = False
        with self.assertRaises(ValueError):
            ArmModel(self.geo, self.raw)

    def test_far_target(self):
        self.assertEqual(self.model.solve([1000, 0, 0], [0, 0, 0])["status"], "no_solution")
        with self.assertRaises(ValueError):
            self.model.line(self.q, [5000, 0, 0])


class AdapterTests(unittest.TestCase):
    def test_offset_antenna(self):
        f = init(fused(antenna_xy_m=[0.4, 0.1]))
        self.assertAlmostEqual(f.contract(1000.0)["x_m"], -0.4)
        self.assertAlmostEqual(f.contract(1000.0)["y_m"], -0.1)

    def test_calibration_feedback(self):
        from phase4_calibration import assess

        data = [
            dict(kind=k, reference=r, observed=r * 0.95, seconds=4, stopping_m=0.06)
            for k, r in (("straight", 1), ("left", 1), ("right", -1))
            for _ in range(3)
        ]
        self.assertFalse(assess(data)["verified"])
        data[-1]["observed"] = 0.1
        with self.assertRaises(ValueError):
            assess(data)

    def test_ros_scan_decode(self):
        from mapping.ros_cloud import decode

        payload = encode_scan("a" * 32, 1, 10, np.tile([0.1, 0.2, 1.0], (124, 1)))
        self.assertEqual(decode(payload, 10.1)[3], 124)
        with self.assertRaises(ValueError):
            decode(payload, 12.0)
