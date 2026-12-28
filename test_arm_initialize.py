# test_arm_initialize.py - simulated-serial tests for the mandatory AR4
# init/calibration state machine (hermes_plugin/rover_control/arm_state.py
# + tools.py's arm_initialize/arm_get_status/arm_move_*). No physical
# calibration or movement happens here - every AR4RobotV8 method the
# controller would call is monkeypatched to a canned reply, same spirit
# as battery_monitor's own stubbed-litime_ble tests.
#
# Imported the same way Hermes's own plugin loader does: add
# hermes_plugin/ to sys.path, then `import rover_control.tools` treats
# the plugin directory itself as the top-level package (its __init__.py
# uses `from . import tools`) - see rover_control/__init__.py.

import json
import os
import sys
import unittest
from unittest.mock import patch
import tempfile
from pathlib import Path

_PROJECT_DIR = os.path.dirname(os.path.abspath(__file__))
os.environ.setdefault("ROVER_PROJECT_DIR", _PROJECT_DIR)
sys.path.insert(0, os.path.join(_PROJECT_DIR, "hermes_plugin"))

import rover_control.tools as tools  # noqa: E402
from rover_control.arm_state import ARM_STATE, STATES  # noqa: E402

HELLO_OK = {
    "DriverModel": "TST", "FirmwareVersion": "8.1", "RobotModel": "AR4",
    "RobotVersion": "MK3", "SerialNumber": "0001", "AssetTag": "",
    "Configured": True,
}


class FakeArm:
    """Stands in for ar4_v8_client.AR4RobotV8 - no serial port touched.
    Call sequences/results for home_robot() etc. are set per-test via
    the attributes below rather than a fixed script, since different
    tests need different (and sometimes mid-sequence-changing) replies."""

    def __init__(self):
        self.connected = False
        self.hello_reply = dict(HELLO_OK)
        self.update_params_reply = "PARAMETERS_UPDATED"
        self.encoder_loop_mode = "111111"
        self.config_ext_axis_reply = {"ok": True, "raw": "Ext_Axes_Calebrated"}
        self.limit_switches_reply = " J1 = 0   J2 = 0   J3 = 0   J4 = 0   J5 = 0   J6 = 0"
        self.home_stages = [
            {"stage": "home_j9", "reply": {"msg": "robot_pos"}},
            {"stage": "home_j7_j8", "reply": {"msg": "robot_pos"}},
            {"stage": "home_j2", "reply": {"msg": "robot_pos"}},
            {"stage": "home_j1_j3", "reply": {"msg": "robot_pos"}},
            {"stage": "home_j4_j5", "reply": {"msg": "robot_pos"}},
            {"stage": "home_j6", "reply": {"msg": "robot_pos"}},
        ]
        self.joints = [0.0] * 6
        self.ext_axes = [0.0, 0.0, 0.0]
        self.pose = [100.0, 0.0, 200.0, 0.0, 0.0, 0.0]
        self.move_reply = {"msg": "robot_pos"}
        self.sent_moves = []  # [(j1..j6, j7, j8, j9)] - what move_joints actually sent

    def is_connected(self):
        return self.connected

    def connect(self):
        self.connected = True
        return True

    def disconnect(self):
        self.connected = False

    def stop(self):
        pass

    def hello(self):
        return self.hello_reply

    def update_params(self, config_file=None):
        return self.update_params_reply

    def config_ext_axis(self, j7, j8, j9):
        return self.config_ext_axis_reply

    def test_limit_switches(self):
        return self.limit_switches_reply

    def home_robot(self, include_ext_axes=True):
        return self.home_stages

    def home_joints_ordered(self, joints):
        return [{"stage": f"home_j{j}", "reply": self.move_reply} for j in joints]

    def home_joints(self, joints):
        return self.move_reply

    def zero_j7(self):
        return {"msg": "robot_pos"}

    def zero_j8(self):
        return {"msg": "robot_pos"}

    def zero_j9(self):
        return {"msg": "robot_pos"}

    def get_joints(self):
        return list(self.joints)

    def get_ext_axes(self):
        return list(self.ext_axes) if self.ext_axes is not None else None

    def get_pose(self):
        return list(self.pose) if self.pose is not None else None

    def move_joints(self, joints, speed=25):
        ext = self.get_ext_axes()
        self.sent_moves.append((list(joints), list(ext) if ext else None))
        return self.move_reply

    def move_cartesian(self, x, y, z, rx, ry, rz, speed=25):
        return self.move_reply

    def move_ext_axes(self, j7, j8, j9, speed=25):
        return self.move_reply


class ArmInitializeTests(unittest.TestCase):
    def setUp(self):
        runtime = tempfile.TemporaryDirectory()
        self.addCleanup(runtime.cleanup)
        runtime_patch = patch.object(tools.ops, "ROOT", Path(runtime.name))
        runtime_patch.start()
        self.addCleanup(runtime_patch.stop)
        mode_patch = patch.dict(os.environ, {"ROVER_REQUIRE_CONTROL_LEASE": "0"})
        mode_patch.start()
        self.addCleanup(mode_patch.stop)
        self.fake = FakeArm()
        self._real_arm = tools._arm
        tools._arm = self.fake
        # Fresh state machine per test, not whatever the last test left behind.
        ARM_STATE._state = "DISCONNECTED"
        ARM_STATE._fault = None
        ARM_STATE._firmware_info = {}
        ARM_STATE._calibrated_axes = []
        ARM_STATE._last_calibration_ts = None
        tools._ARM_MAINTENANCE = False
        # arm_initialize calls the platform bridge for context only (best
        # effort) - point it at something that always fails fast rather
        # than actually hitting loopback:8765 in a test run.
        self._real_bridge_call = tools._bridge_call
        tools._bridge_call = lambda cmd: (_ for _ in ()).throw(RuntimeError("no bridge in tests"))

    def tearDown(self):
        tools._arm = self._real_arm
        tools._bridge_call = self._real_bridge_call

    def _init(self, confirmed, **extra):
        return json.loads(tools.arm_initialize(dict({"operator_confirmed": confirmed}, **extra)))

    # 1. Successful initialization ----------------------------------
    def test_successful_initialization(self):
        prep = self._init(False)
        self.assertEqual(prep["state"], "CALIBRATION_REQUIRED")
        self.assertEqual(prep["encoder_loop_mode"], "111111")
        self.assertEqual(ARM_STATE.get(), "CALIBRATION_REQUIRED")

        result = self._init(True)
        self.assertEqual(result["state"], "READY")
        self.assertTrue(result["movement_allowed"])
        self.assertEqual(result["encoder_loop_mode"], "111111")
        self.assertEqual(ARM_STATE.get(), "READY")
        self.assertEqual(ARM_STATE.snapshot()["calibrated_axes"], list(range(1, 10)))

    # 2. Incorrect firmware version -----------------------------------
    def test_incorrect_firmware_version(self):
        self.fake.hello_reply = dict(HELLO_OK, FirmwareVersion="6.5")
        result = self._init(False)
        self.assertIn("error", result)
        self.assertIn("6.5", result["error"])
        self.assertEqual(ARM_STATE.get(), "FAULT")

    def test_delayed_position_not_labeled_firmware_version_mismatch(self):
        self.fake.hello_reply = {"msg": "robot_pos", "j": [0.0] * 6, "pose": [0.0] * 9}
        result = self._init(False)
        self.assertIn("serial synchronization", result["error"])
        self.assertEqual(ARM_STATE.get(), "FAULT")
        self.assertEqual(ARM_STATE.snapshot()["calibrated_axes"], [])

    def test_external_timeout_blocks_confirmed_init_before_recovery(self):
        self._init(False)
        self._init(True)
        def timeout(*a, **kw):
            self.fake.serial_sync_required = True
            return None
        self.fake.move_ext_axes = timeout
        result = json.loads(tools.arm_move_ext_axes({"j8": 320.0}))
        self.assertEqual(result["error"], "ARM_MOTION_COMPLETION_UNCONFIRMED")
        self.assertFalse(result["retry_allowed"])
        self.assertFalse(ARM_STATE.snapshot()["movement_allowed"])
        with patch.object(self.fake, "hello", side_effect=AssertionError("no handshake")), \
             patch.object(self.fake, "home_robot", side_effect=AssertionError("no homing")):
            result = self._init(True)
        self.assertIn("ARM_SERIAL_RECOVERY_REQUIRED", result["error"])
        self.assertFalse(ARM_STATE.snapshot()["movement_allowed"])

    def test_confirmed_init_that_discovers_late_reply_cannot_home(self):
        self._init(False)
        def delayed_hello():
            self.fake.serial_prepare_required = True
            return dict(HELLO_OK)
        with patch.object(self.fake, "hello", side_effect=delayed_hello), \
             patch.object(self.fake, "home_robot", side_effect=AssertionError("no homing")):
            result = self._init(True)
        self.assertIn("ARM_SERIAL_RECOVERY_REQUIRED", result["error"])
        self.assertFalse(ARM_STATE.snapshot()["movement_allowed"])

    # 3. Parameter loading failure ------------------------------------
    def test_parameter_loading_failure(self):
        self.fake.update_params_reply = "UPDATE FAILED: garbage"
        result = self._init(False)
        self.assertIn("error", result)
        self.assertEqual(ARM_STATE.get(), "FAULT")

    # 4. Calibration failure -------------------------------------------
    def test_calibration_failure(self):
        self.fake.home_stages = [
            {"stage": "home_j9", "reply": {"msg": "robot_pos"}},
            {"stage": "home_j7_j8", "reply": {"msg": "error", "data": "limit switch not found"}},
        ]
        self._init(False)
        result = self._init(True)
        self.assertIn("error", result)
        self.assertEqual(ARM_STATE.get(), "FAULT")
        self.assertEqual(ARM_STATE.snapshot()["calibrated_axes"], [])

    # 5. Calibration timeout --------------------------------------------
    def test_calibration_timeout(self):
        self.fake.home_stages = [
            {"stage": "home_j9", "reply": {"msg": "robot_pos"}},
            {"stage": "home_j7_j8", "reply": None},
        ]
        self._init(False)
        result = self._init(True)
        self.assertIn("error", result)
        self.assertIn("timed out", result["error"])
        self.assertEqual(ARM_STATE.get(), "FAULT")

    # 6. Movement attempted before calibration --------------------------
    def test_movement_blocked_before_calibration(self):
        result = json.loads(tools.arm_move_joints({"joints": [0, 0, 0, 0, 0, 0]}))
        self.assertEqual(result["error"], "ARM_NOT_CALIBRATED")
        self.assertFalse(result["movement_allowed"])
        self.assertEqual(result["required_action"], "arm_initialize")
        self.assertEqual(self.fake.sent_moves, [])

    # 7. Movement after successful calibration ---------------------------
    def test_movement_allowed_after_calibration(self):
        self._init(False)
        self._init(True)
        self.assertEqual(ARM_STATE.get(), "READY")
        result = json.loads(tools.arm_move_joints({"joints": [10, 20, 30, 40, 50, 60]}))
        self.assertNotIn("error", result)
        self.assertEqual(len(self.fake.sent_moves), 1)

    # 8. Controller disconnection and reconnection ------------------------
    def test_disconnect_invalidates_and_reconnect_still_requires_calibration(self):
        self._init(False)
        self._init(True)
        self.assertEqual(ARM_STATE.get(), "READY")

        # Simulate a dropped connection discovered on the next call.
        self.fake.connected = False
        tools._ensure_arm_connected()
        self.assertEqual(ARM_STATE.get(), "CALIBRATION_REQUIRED")

        result = json.loads(tools.arm_move_joints({"joints": [0, 0, 0, 0, 0, 0]}))
        self.assertEqual(result.get("error"), "ARM_NOT_CALIBRATED")

    # 9. Emergency stop during calibration --------------------------------
    def test_emergency_stop_during_calibration(self):
        self.fake.home_stages = [
            {"stage": "home_j9", "reply": {"msg": "robot_pos"}},
            {"stage": "home_j7_j8", "reply": {"msg": "robot_pos", "flag": "EB"}},
        ]
        self._init(False)
        result = self._init(True)
        self.assertIn("error", result)
        self.assertEqual(ARM_STATE.get(), "EMERGENCY_STOP")
        self.assertEqual(ARM_STATE.snapshot()["calibrated_axes"], [])

    # 10. Preservation of external-axis positions during a 6-DOF move -----
    def test_move_joints_preserves_ext_axes(self):
        self._init(False)
        self._init(True)
        self.fake.ext_axes = [12.5, 3.0, 7.0]
        json.loads(tools.arm_move_joints({"joints": [1, 2, 3, 4, 5, 6]}))
        sent_joints, sent_ext = self.fake.sent_moves[-1]
        self.assertEqual(sent_ext, [12.5, 3.0, 7.0])

    # 11. Missing/invalid position feedback --------------------------------
    def test_missing_position_feedback_blocks_ready(self):
        self.fake.ext_axes = None  # get_ext_axes() -> None, e.g. a short/missing pose
        self._init(False)
        result = self._init(True)
        self.assertIn("error", result)
        self.assertNotEqual(ARM_STATE.get(), "READY")

    def test_arm_move_ext_axes_rejects_when_position_unreadable(self):
        self._init(False)
        self._init(True)
        self.fake.ext_axes = None
        result = json.loads(tools.arm_move_ext_axes({"j7": 1.0}))
        self.assertIn("error", result)

    # 12. EC (encoder discrepancy) flag halts calibration like EB --------
    def test_encoder_discrepancy_flag_during_calibration(self):
        self.fake.home_stages = [
            {"stage": "home_j9", "reply": {"msg": "robot_pos"}},
            {"stage": "home_j7_j8", "reply": {"msg": "robot_pos", "flag": "EC100000"}},
        ]
        self._init(False)
        result = self._init(True)
        self.assertIn("error", result)
        self.assertEqual(ARM_STATE.get(), "FAULT")
        self.assertEqual(ARM_STATE.snapshot()["calibrated_axes"], [])

    # 13. Per-axis readiness: ready globally but J7-9 never calibrated ----
    def test_ext_axes_move_rejected_when_only_j1_j6_calibrated(self):
        self._init(False)
        self._init(True, include_ext_axes=False)
        self.assertEqual(ARM_STATE.get(), "READY")
        result = json.loads(tools.arm_move_ext_axes({"j7": 1.0}))
        self.assertEqual(result["error"], "AXES_NOT_CALIBRATED")
        self.assertFalse(result["movement_allowed"])
        self.assertEqual(result["uncalibrated_axes"], [7, 8, 9])

        # J1-J6 moves are unaffected - still calibrated.
        ok_result = json.loads(tools.arm_move_joints({"joints": [1, 2, 3, 4, 5, 6]}))
        self.assertNotIn("error", ok_result)

    # 14. operator_confirmed arriving as the string "false" is rejected ---
    def test_operator_confirmed_string_false_is_not_truthy(self):
        prep = self._init(False)
        self.assertEqual(prep["state"], "CALIBRATION_REQUIRED")

        result = json.loads(tools.arm_initialize({"operator_confirmed": "false"}))
        self.assertEqual(result["state"], "CALIBRATION_REQUIRED")
        self.assertNotEqual(ARM_STATE.get(), "READY")

    def test_operator_confirmed_string_true_is_truthy(self):
        self._init(False)
        result = json.loads(tools.arm_initialize({"operator_confirmed": "true"}))
        self.assertEqual(result["state"], "READY")

    # 15. test_limit_switches failure aborts init before any motion -------
    def test_limit_switch_check_failure_aborts_init(self):
        def _boom():
            raise RuntimeError("serial timeout")
        self.fake.test_limit_switches = _boom
        result = self._init(False)
        self.assertIn("error", result)
        self.assertEqual(ARM_STATE.get(), "FAULT")

    # 16. A bad zero_j7/j8/j9 reply aborts init, doesn't reach READY ------
    def test_bad_zero_reply_blocks_ready(self):
        self.fake.zero_j7 = lambda: {"msg": "error", "data": "zero failed"}
        self._init(False)
        result = self._init(True)
        self.assertIn("error", result)
        self.assertNotEqual(ARM_STATE.get(), "READY")

    # 17. Out-of-range joint reading after calibration blocks READY -------
    def test_out_of_range_joint_reading_blocks_ready(self):
        import rover_control.tools as _t
        if _t._JOINT_LIMITS is None:
            self.skipTest("no joint-limits config loaded in this environment")
        self.fake.joints = [999.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        self._init(False)
        result = self._init(True)
        self.assertIn("error", result)
        self.assertNotEqual(ARM_STATE.get(), "READY")

    # 18. arm_home/_ordered/_joints require operator_confirmed ------------
    def test_arm_home_requires_operator_confirmed(self):
        result = json.loads(tools.arm_home({}))
        self.assertIn("error", result)
        self.assertEqual(self.fake.connected, False)

        result = json.loads(tools.arm_home({"operator_confirmed": True}))
        self.assertNotIn("error", result)

    def test_arm_home_ordered_requires_operator_confirmed(self):
        result = json.loads(tools.arm_home_ordered({"joints": [1, 2]}))
        self.assertIn("error", result)

        result = json.loads(tools.arm_home_ordered({"joints": [1, 2], "operator_confirmed": True}))
        self.assertNotIn("error", result)

    def test_arm_home_joints_requires_operator_confirmed(self):
        result = json.loads(tools.arm_home_joints({"joints": [1]}))
        self.assertIn("error", result)

        result = json.loads(tools.arm_home_joints({"joints": [1], "operator_confirmed": True}))
        self.assertNotIn("error", result)


class ArmStateUnitTests(unittest.TestCase):
    def setUp(self):
        self.state = __import__("rover_control.arm_state", fromlist=["ArmState"]).ArmState()

    def test_states_tuple_is_complete(self):
        expected = {
            "DISCONNECTED", "CONNECTED", "INITIALIZING", "PARAMETERS_LOADED",
            "CALIBRATION_REQUIRED", "CALIBRATING", "VERIFYING", "READY",
            "FAULT", "EMERGENCY_STOP",
        }
        self.assertEqual(set(STATES), expected)

    def test_invalidate_does_not_upgrade_worse_states(self):
        self.state.enter_fault("bench test")
        self.state.invalidate("some other reason")
        self.assertEqual(self.state.get(), "FAULT")

    def test_mark_calibrated_merges_not_replaces(self):
        self.state.mark_calibrated([1, 2, 3])
        self.state.mark_calibrated([9])
        self.assertEqual(self.state.snapshot()["calibrated_axes"], [1, 2, 3, 9])

    def test_observe_reply_detects_physical_estop(self):
        detected = self.state.observe_reply({"msg": "robot_pos", "flag": "EB"})
        self.assertTrue(detected)
        self.assertEqual(self.state.get(), "EMERGENCY_STOP")

    def test_observe_reply_ignores_normal_reply(self):
        self.state._set("READY")
        detected = self.state.observe_reply({"msg": "robot_pos", "flag": ""})
        self.assertFalse(detected)
        self.assertEqual(self.state.get(), "READY")


if __name__ == "__main__":
    unittest.main()
