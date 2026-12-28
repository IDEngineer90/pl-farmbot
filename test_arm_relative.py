"""Simulated-controller tests: never connect to physical hardware."""
import json
import os
import threading
import unittest
import tempfile
from pathlib import Path
from unittest.mock import patch

from test_arm_initialize import FakeArm, tools, ARM_STATE
from rover_control import register


class RelativeFake(FakeArm):
    def __init__(self):
        super().__init__()
        self.connected = True
        self.joints = [1., 2., 3., 4., 45., 0.25]
        self.ext_axes = [12.5, 3., 7.]
        self.reads = 0
        self.stops = 0
        self.pending = None

    def get_position(self):
        self.reads += 1
        return {"msg": "robot_pos", "j": list(self.joints),
                "pose": self.pose + self.ext_axes, "flag": ""}

    def send_joint_targets(self, joints, ext_axes, speed=25):
        self.sent_moves.append((list(joints), list(ext_axes), speed))
        self.pending = (list(joints), list(ext_axes))

    def wait_joint_targets(self):
        self.joints, self.ext_axes = self.pending
        return {"msg": "robot_pos", "j": list(self.joints),
                "pose": self.pose + self.ext_axes, "flag": ""}

    def stop(self):
        self.stops += 1


class RelativeToolTests(unittest.TestCase):
    def setUp(self):
        runtime = tempfile.TemporaryDirectory()
        self.addCleanup(runtime.cleanup)
        runtime_patch = patch.object(tools.ops, "ROOT", Path(runtime.name))
        runtime_patch.start()
        self.addCleanup(runtime_patch.stop)
        mode_patch = patch.dict(os.environ, {"ROVER_REQUIRE_CONTROL_LEASE": "0"})
        mode_patch.start()
        self.addCleanup(mode_patch.stop)
        self.fake = RelativeFake()
        self.patches = [
            patch.object(tools, "_arm", self.fake),
            patch.object(tools, "_ARM_MAINTENANCE", False),
            patch.object(tools, "_arm_stop_generation", 0),
            patch.object(tools, "_bridge_call", side_effect=RuntimeError("no bridge")),
        ]
        for p in self.patches:
            p.start()
            self.addCleanup(p.stop)
        ARM_STATE.note_disconnected()
        ARM_STATE.note_connected()
        ARM_STATE.mark_calibrated(range(1, 10))
        ARM_STATE.advance("READY")
        self.addCleanup(ARM_STATE.note_disconnected)

    def move(self, **kwargs):
        return json.loads(tools.arm_move_joint_relative(
            {"joint": 3, "degrees": 5, **kwargs}))

    def test_registration(self):
        registered = {}
        class Context:
            def register_tool(self, **kwargs):
                registered[kwargs["name"]] = kwargs
        register(Context())
        tool = registered["arm_move_joint_relative"]
        self.assertIs(tool["handler"].__wrapped__, tools.arm_move_joint_relative)
        self.assertEqual(tool["schema"]["parameters"]["properties"]["joint"]["minimum"], 1)
        self.assertEqual(tool["schema"]["parameters"]["properties"]["speed"]["default"], 5)

    def test_j3_positive_and_hold_all_other_axes(self):
        result = self.move()
        self.assertTrue(result["success"], result)
        self.assertEqual(self.fake.reads, 1)
        self.assertEqual(self.fake.sent_moves, [
            ([1., 2., 8., 4., 45., 0.25], [12.5, 3., 7.], 5)])
        self.assertEqual(result["before_degrees"], 3.)
        self.assertEqual(result["target_degrees"], 8.)
        self.assertEqual(result["reported_degrees"], 8.)
        self.assertEqual(ARM_STATE.get(), "READY")

    def test_j5_and_j6_negative_delta(self):
        self.assertTrue(self.move(joint=5, degrees=-2.5, speed=3)["success"])
        self.assertTrue(self.move(joint=6, degrees=-1)["success"])
        self.assertEqual(self.fake.joints, [1., 2., 3., 4., 42.5, -0.75])
        self.assertEqual(self.fake.sent_moves[0][2], 3)

    def test_bad_arguments_no_motion_or_position_read(self):
        for bad in ({"joint": 0}, {"joint": 7}, {"joint": True}, {"joint": 3.5},
                    {"joint": "3"}, {"degrees": 0}, {"degrees": True},
                    {"degrees": float("nan")}, {"degrees": float("inf")},
                    {"degrees": "5"}, {"degrees": 10**400}, {"speed": 0},
                    {"speed": 101}, {"speed": float("nan")}, {"speed": True}):
            with self.subTest(bad=bad):
                self.assertIn("error", self.move(**bad))
        self.assertEqual(self.fake.reads, 0)
        self.assertEqual(self.fake.sent_moves, [])

    def test_target_limit_rejected_not_clamped(self):
        self.fake.joints[2] = 50
        self.assertIn("outside limits", self.move()["error"])
        self.assertEqual(self.fake.sent_moves, [])
        self.assertEqual(ARM_STATE.get(), "READY")

    def test_starting_joint_out_of_bounds(self):
        self.fake.joints[4] = 200
        self.assertIn("error", self.move())
        self.assertEqual(self.fake.sent_moves, [])
        self.assertNotEqual(ARM_STATE.get(), "READY")

    def test_missing_limits_fail_closed(self):
        for name in ("_JOINT_LIMITS", "_EXT_AXIS_LIMITS"):
            with patch.object(tools, name, None):
                self.assertIn("error", self.move())
        self.assertEqual(self.fake.reads, 0)
        self.assertEqual(self.fake.sent_moves, [])

    def test_not_calibrated_or_fault(self):
        for state in ("CALIBRATION_REQUIRED", "FAULT", "EMERGENCY_STOP"):
            ARM_STATE.advance(state)
            result = self.move()
            self.assertEqual(result["error"], "ARM_NOT_CALIBRATED")
        self.assertEqual(self.fake.reads, 0)
        self.assertEqual(self.fake.sent_moves, [])

    def test_external_reference_required(self):
        ARM_STATE.invalidate("test")
        ARM_STATE.mark_calibrated(range(1, 7))
        ARM_STATE.advance("READY")
        result = self.move()
        self.assertEqual(result["error"], "AXES_NOT_CALIBRATED")
        self.assertEqual(result["uncalibrated_axes"], [7, 8, 9])
        self.assertEqual(self.fake.sent_moves, [])

    def test_unreadable_position_is_not_replaced_with_zero(self):
        self.fake.get_position = lambda: None
        self.assertIn("error", self.move())
        self.assertFalse(ARM_STATE.snapshot()["movement_allowed"])
        self.assertEqual(self.fake.sent_moves, [])

    def test_nonfinite_joint_feedback(self):
        self.fake.joints[2] = float("nan")
        self.assertIn("error", self.move())
        self.assertEqual(self.fake.sent_moves, [])

    def test_invalid_external_position(self):
        self.fake.ext_axes[0] = -2
        self.assertIn("error", self.move())
        self.assertEqual(self.fake.sent_moves, [])

    def test_stop_flag_before_dispatch(self):
        clean = self.fake.get_position()
        for flag, state in (("EB", "EMERGENCY_STOP"), ("EC001000", "FAULT"),
                            ("UNKNOWN", "FAULT")):
            ARM_STATE.mark_calibrated(range(1, 10))
            ARM_STATE.advance("READY")
            self.fake.get_position = lambda: dict(clean, flag=flag)
            self.assertIn("error", self.move())
            self.assertEqual(ARM_STATE.get(), state)
        self.assertEqual(self.fake.sent_moves, [])

    def test_stop_during_position_read(self):
        read = self.fake.get_position
        def stop_then_reply():
            self.assertEqual(json.loads(tools.arm_stop({}))["status"], "stop sent")
            return read()
        self.fake.get_position = stop_then_reply
        self.assertIn("error", self.move())
        self.assertEqual(self.fake.sent_moves, [])
        self.assertEqual(self.fake.stops, 1)

    def test_stop_during_reply_wait(self):
        wait = self.fake.wait_joint_targets
        def stopped():
            tools.robot_stop({})
            return wait()
        self.fake.wait_joint_targets = stopped
        self.assertIn("error", self.move())
        self.assertEqual(len(self.fake.sent_moves), 1)
        self.assertFalse(ARM_STATE.snapshot()["movement_allowed"])
        self.assertEqual(self.fake.stops, 1)

    def test_firmware_error_after_dispatch_no_retry(self):
        self.fake.wait_joint_targets = lambda: {"msg": "error", "data": "limit"}
        self.assertIn("error", self.move())
        self.assertEqual(len(self.fake.sent_moves), 1)
        self.assertFalse(ARM_STATE.snapshot()["movement_allowed"])

    def test_firmware_timeout(self):
        self.fake.wait_joint_targets = lambda: None
        self.assertIn("error", self.move())
        self.assertEqual(len(self.fake.sent_moves), 1)
        self.assertFalse(ARM_STATE.snapshot()["movement_allowed"])

    def test_estop_after_dispatch(self):
        def stopped():
            return dict(self.fake.get_position(), flag="EB")
        self.fake.wait_joint_targets = stopped
        self.assertIn("error", self.move())
        self.assertEqual(ARM_STATE.get(), "EMERGENCY_STOP")
        self.assertEqual(len(self.fake.sent_moves), 1)

    def test_mismatch_is_failure_no_retry(self):
        self.fake.wait_joint_targets = self.fake.get_position
        result = self.move()
        self.assertEqual(result["error"], "POSITION_MISMATCH")
        self.assertFalse(result["success"])
        self.assertEqual(len(self.fake.sent_moves), 1)
        self.assertFalse(ARM_STATE.snapshot()["movement_allowed"])

    def test_overlap_not_queued_and_stop_still_available(self):
        started, release = threading.Event(), threading.Event()
        read = self.fake.get_position
        def wait_for_read():
            started.set()
            if not release.wait(2):
                raise AssertionError("test timed out")
            return read()
        self.fake.get_position = wait_for_read
        results = []
        thread = threading.Thread(target=lambda: results.append(self.move()))
        thread.start()
        try:
            self.assertTrue(started.wait(2))
            self.assertEqual(self.move()["error"], "ARM_BUSY")
            self.assertEqual(json.loads(tools.arm_move_joints(
                {"joints": [0] * 6}))["error"], "ARM_BUSY")
            self.assertEqual(json.loads(tools.arm_get_joints({}))["error"], "ARM_BUSY")
            self.assertEqual(json.loads(tools.arm_stop({}))["status"], "stop sent")
        finally:
            release.set()
            thread.join(2)
        self.assertFalse(thread.is_alive())
        self.assertIn("error", results[0])
        self.assertEqual(self.fake.sent_moves, [])


if __name__ == "__main__":
    unittest.main()
