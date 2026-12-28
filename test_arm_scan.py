"""All poses, images, approvals and bridge responses in these tests are synthetic."""

import ast
import json
import os
from pathlib import Path
import tempfile
import threading
import time
import unittest
from unittest.mock import patch, Mock

import numpy as np
from test_task_tools import ARM_STATE, RelativeFake, adv, ops, tools, register, fixture, traj
from rover_control import scan_tools as scan

YES = dict(operator_confirmed=True, base_and_aux_isolated=True)


class SurveyTests(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name)
        self.arm = RelativeFake()
        self.park = self.arm.joints.copy()
        self.views = 0
        self.value = 1000
        self.idle = True
        self.clear = True
        self.serial = "wrist"
        self.on_capture = lambda: None
        self.passing = {"path_validated": True, "scene_sha256": "s", "geometry_sha256": "g"}
        for p in (
            patch.object(ops, "ROOT", self.root),
            patch.object(adv, "PROJECT", self.root),
            patch.object(tools, "_arm", self.arm),
            patch.object(tools, "_ARM_MAINTENANCE", False),
            patch.object(tools, "_arm_stop_generation", 0),
            patch.object(tools, "_bridge_call", self.bridge),
            patch.object(tools, "_CAPTURES_DIR", str(self.root)),
            patch.object(traj, "check_local", return_value=self.passing),
            patch.dict(
                os.environ,
                {
                    "ROVER_REQUIRE_CONTROL_LEASE": "0",
                    "ROVER_ARM_SCAN_LIVE": "1",
                    "ROVER_MAPPING_RUNTIME": str(self.root),
                },
            ),
        ):
            p.start()
            self.addCleanup(p.stop)
        ARM_STATE.note_disconnected()
        ARM_STATE.note_connected()
        ARM_STATE.mark_calibrated(range(1, 10))
        ARM_STATE.advance("READY")
        self.addCleanup(ARM_STATE.note_disconnected)
        ops.write(
            self.root / "autonomy_envelope.json",
            dict(park_joints=self.park, park_ext_axes=self.arm.ext_axes),
        )
        ops.write(
            self.root / "arm_scan_config.json",
            dict(verified=True, camera_serial=self.serial, settle_ms=500, speed=1),
        )

    def bridge(self, doc):
        if doc["cmd"] == "get_status":
            return dict(
                scan_hold=ops.read(scan.hold(), {}).get("scan_id"),
                camera_serial=self.serial,
                mode="MANUAL",
                maintenance_mode=False,
                last_cmd="S",
                drive_pending=not self.idle,
            )
        if doc["cmd"] == "check_clearance":
            return dict(state="clear", fresh=self.clear, frame_timestamp=time.time())
        self.assertEqual(doc["cmd"], "capture_image")
        self.assertEqual(doc["scan_id"], ops.read(scan.hold())["scan_id"])
        self.views += 1
        self.on_capture()
        import cv2

        rgb, raw = str(self.root / "test.jpg"), str(self.root / "test.png")
        cv2.imwrite(rgb, np.zeros((12, 12, 3), np.uint8))
        cv2.imwrite(raw, np.full((12, 12), self.value, np.uint16))
        return dict(
            camera_serial=self.serial,
            frame_id=self.views,
            captured_at=time.time(),
            intrinsics={},
            color_image_path=rgb,
            raw_path=raw,
            width=12,
            height=12,
            depth_scale_m=0.001,
        )

    def call(self, fn, **args):
        return json.loads(fn(args))

    def teach(self):
        with patch.object(scan.time, "sleep"):
            for j, p in enumerate(scan.COLUMNS):
                self.arm.joints[0] = j + 2.0
                result = self.call(scan.arm_scan_teach_position, position=p, **YES)
                self.assertNotIn("error", result)
        self.arm.joints = self.park.copy()

    def plan(self, approve=True):
        plan = self.call(scan.arm_scan_surroundings)["plan"]
        if approve:
            ops.write(
                ops.plan_path(plan["plan_id"], "approvals"),
                dict(plan_sha256=plan["plan_sha256"], validator=traj.VALIDATOR, **self.passing),
            )
        return plan["plan_id"]

    def execute(self, key):
        with patch.object(threading.Event, "wait", return_value=False):
            return self.call(scan.arm_scan_execute, plan_id=key, **YES)

    def release(self, key):
        return self.call(scan.arm_scan_release, scan_id=key, park_verified=True, **YES)

    def test_registration_and_empty_preview(self):
        registry = {}

        class Context:
            def register_tool(self, **kw):
                registry[kw["name"]] = kw

        register(Context())
        manifest = Path(scan.__file__).with_name("plugin.yaml").read_text()
        for name in scan.TOOLS:
            self.assertIn("  - " + name + "\n", manifest)
            self.assertIs(registry[name]["handler"].__wrapped__, getattr(scan, name))
        self.assertEqual(self.call(scan.arm_scan_surroundings)["missing_positions"], scan.COLUMNS)
        self.assertEqual(self.arm.reads, 0)
        self.assertEqual(self.arm.sent_moves, [])

    def test_no_unconfirmed_teaching_or_coordinates(self):
        for params in (
            dict(position="left", operator_confirmed=False, base_and_aux_isolated=True),
            dict(position="../move", **YES),
            dict(position="left", joints=[0] * 6, **YES),
        ):
            self.assertIn("error", self.call(scan.arm_scan_teach_position, **params))
        self.assertEqual(self.arm.reads, 0)

    def test_custom_and_return_preview(self):
        self.teach()
        args = dict(pattern="small", positions=["left", "right"])
        self.assertNotIn("error", self.call(scan.arm_scan_create_pattern, **args))
        self.assertIn("error", self.call(scan.arm_scan_create_pattern, **args))
        plan = self.call(scan.arm_scan_preview, pattern="small")["plan"]
        self.assertEqual(plan["kind"], "arm_scan")
        self.assertEqual([p[0] for p in plan["waypoints"]], [2, 4, 1])
        self.arm.joints[0] = 4
        self.assertIn("error", self.call(scan.arm_scan_surroundings))
        self.assertEqual(
            self.call(scan.arm_return_to_navigation_pose)["plan"]["waypoints"], [self.park]
        )
        self.assertFalse(self.arm.sent_moves)

    def test_disabled_unapproved_and_generic_bypass(self):
        self.teach()
        self.assertIn("error", self.execute(self.plan(False)))
        key = self.plan()
        with patch.dict(os.environ, {"ROVER_ARM_SCAN_LIVE": "0"}):
            self.assertIn("disabled", self.execute(key)["error"])
        self.assertIn(
            "error",
            self.call(adv.arm_execute_sequence, plan_id=key, execute=True, operator_confirmed=True),
        )
        self.assertIn(
            "error", self.call(scan.arm_scan_execute, plan_id=key, operator_confirmed=True)
        )
        self.assertFalse(self.arm.sent_moves)

    def test_camera_base_mapping_and_reteach(self):
        self.teach()
        key = self.plan()
        self.idle = False
        self.assertIn("error", self.execute(key))
        self.idle = True
        self.serial = "other"
        self.assertIn("error", self.execute(key))
        self.serial = "wrist"
        marker = self.root / "capture.enabled"
        marker.touch()
        self.assertIn("error", self.execute(key))
        marker.unlink()
        p = scan.saved("points", "left")
        ops.write(p, dict(ops.read(p), taught_at=1))
        self.assertIn("error", self.execute(key))
        self.assertFalse(self.arm.sent_moves)

    def test_failure_retains_hold_no_blind_return(self):
        self.teach()
        key = self.plan()
        self.on_capture = lambda: setattr(self, "serial", "other")
        self.assertFalse(self.execute(key)["success"])
        self.assertEqual(len(self.arm.sent_moves), 1)
        self.assertTrue(scan.hold().exists())
        self.assertEqual(self.call(scan.robot_scan_coverage, scan_id=key)["missing"], scan.COLUMNS)
        self.assertIn("error", self.release(key))

    def test_stop_during_capture(self):
        self.teach()
        key = self.plan()
        self.on_capture = lambda: self.call(scan.arm_scan_stop)
        self.assertIn("error", self.execute(key))
        self.assertEqual(self.arm.stops, 1)
        self.assertEqual(len(self.arm.sent_moves), 1)
        self.assertEqual(scan.run_data(key)["state"], "interrupted")
        self.assertTrue(scan.hold().exists())
        self.assertFalse(self.call(scan.arm_scan_stop)["sent"])

    def test_lost_firmware_reply_requests_stop(self):
        self.teach()
        key = self.plan()
        self.arm.wait_joint_targets = Mock(side_effect=TimeoutError("no reply"))
        result = self.execute(key)
        self.assertFalse(result["success"])
        self.assertEqual(self.arm.stops, 1)
        self.assertTrue(scan.hold().exists())
        self.assertEqual(self.views, 0)

    def test_scene_expires_between_views(self):
        self.teach()
        key = self.plan()
        self.on_capture = lambda: self.passing.update(path_validated=False)
        self.assertFalse(self.execute(key)["success"])
        self.assertEqual(len(self.arm.sent_moves), 1)
        self.assertEqual(self.call(scan.robot_scan_coverage, scan_id=key)["captured"], ["left"])
        self.assertIn("error", self.call(scan.robot_scan_for_object, scan_id=key, object="tray"))

    def test_scan_release_changes_detection_memory(self):
        self.teach()
        key = self.plan()
        result = self.execute(key)
        self.assertTrue(result.get("success"), result)
        self.assertEqual(self.views, 3)
        self.assertEqual(self.arm.joints, self.park)
        self.assertEqual(len(self.arm.sent_moves), 4)
        self.assertTrue(scan.hold().exists())
        self.assertIn("error", self.execute(key))
        self.clear = False
        self.assertIn("error", self.release(key))
        self.clear = True
        self.assertTrue(self.release(key)["released"])
        self.assertFalse(scan.hold().exists())
        self.value = 1200
        other = self.plan()
        self.assertTrue(self.execute(other)["success"])
        args = dict(scan_id=other, previous_id=key)
        self.assertIn(
            "error", self.call(scan.robot_scan_changes, same_base_confirmed=False, **args)
        )
        changes = self.call(scan.robot_scan_changes, same_base_confirmed=True, **args)
        self.assertEqual(changes["views"]["left"]["fraction_over_5cm"], 1.0)
        with patch.object(scan, "object_pixels", return_value=[[1, 2], [1, 2]]):
            rows = self.call(scan.robot_scan_for_object, object="tray", scan_id=key)["candidates"]
            self.assertEqual(rows[0]["median_depth_m"], 1.0)
            self.assertEqual(rows[0]["valid_samples"], 1)
        for _ in range(2):
            response = self.call(
                scan.robot_scan_to_memory, scan_id=key, position="center", name="tray"
            )
            self.assertEqual(response["status"], "queued")
        self.assertEqual(scan.memory.Outbox(self.root).stats()["pending"], 1)
        self.assertEqual(len(self.arm.sent_moves), 8)
        scan.asset(key, "center", ".jpg").write_bytes(b"modified")
        self.assertIn(
            "error",
            self.call(scan.robot_scan_to_memory, scan_id=key, position="center", name="tray"),
        )


class BoundaryTests(unittest.TestCase):
    def test_real_validator_accepts_scan_and_checks_return(self):
        plan, g, s, d = fixture()
        plan.update(kind="arm_scan", waypoints=[[1, 0, 0, 0, 0, 0], [0] * 6])
        self.assertTrue(traj.validate(plan, g, s, d, now=100)["path_validated"])
        plan["waypoints"][1][0] = 100
        failed = traj.validate(plan, g, s, d, now=100)
        self.assertFalse(failed["path_validated"])
        self.assertIn({"segment": 2, "reason": "JOINT_LIMIT"}, failed["violations"])

    def test_bridge_latch_blocks_serial_including_local_commands(self):
        # Extract the real functions without importing the Tk/serial startup script.
        tree = ast.parse(Path(__file__).with_name("PL3.7.py").read_text())
        tree.body = [
            n
            for n in tree.body
            if isinstance(n, ast.FunctionDef)
            and n.name
            in ("_scan_hold", "send", "stop", "_write_navigation", "_timed_drive_is_safe")
        ]
        with tempfile.TemporaryDirectory() as tmp:
            arduino = Mock()
            ns = dict(
                arduino=arduino,
                _serial_lock=threading.RLock(),
                maintenance_mode=False,
                last_cmd="S",
                localization_producer=Mock(runtime=lambda: Path(tmp)),
                json=json,
                time=time,
                _motion=Mock(owner=False),
                _log_motion_event=Mock(),
                RUNNING=True,
                MODE="MANUAL",
                _obstacle_tripped_event=threading.Event(),
                _native_rgbd=False,
            )
            exec(compile(tree, "PL3.7.py", "exec"), ns)
            path = Path(tmp) / "arm_scan_hold.json"
            for content in ('{"scan_id":"test"}', "{"):
                path.write_text(content)
                for cmd in ("F", "R", "U", "D", "3"):
                    ns["send"](cmd)
                ns["_write_navigation"]("B")
                self.assertFalse(ns["_timed_drive_is_safe"]())
            arduino.write.assert_not_called()
            ns["send"]("X")
            arduino.write.assert_called_once_with(b"X\n")
            path.unlink()
            ns["send"]("F")
            arduino.write.assert_called_with(b"F\n")
