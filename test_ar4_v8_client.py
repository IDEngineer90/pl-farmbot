# test_ar4_v8_client.py - unit tests for AR4RobotV8's own methods
# (ar4_v8_client.py), isolated from the Hermes plugin layer. Simulates
# the firmware's replies by monkeypatching get_position()/send_json()/
# read_response() directly on a real AR4RobotV8 instance - no serial
# port is ever opened.
#
# Covers the specific bug this session found and fixed: get_ext_axes()
# used to read joints[6:9] off the "j" field (which the real v8.1
# firmware only ever sends 6 values in - teensy81.ino:1985-1992), so it
# ALWAYS returned None, and move_joint_angles()'s `or [0, 0, 0]`
# fallback ALWAYS fired, silently zeroing J7/J8/J9 on every plain 6-DOF
# move. External axes actually live in "pose"[6:9] (teensy81.ino:1904-
# 1913) - confirmed against the real firmware source, not inferred.

import json
import tempfile
import unittest
from pathlib import Path

from ar4_v8_client import AR4RobotV8


def _robot_pos(j, pose):
    return {"msg": "robot_pos", "j": j, "pose": pose}


class GetPoseAndExtAxesTests(unittest.TestCase):
    def setUp(self):
        self.robot = AR4RobotV8(port="COM_TEST")

    def test_get_pose_returns_six_cartesian_values_not_nine(self):
        self.robot.get_position = lambda: _robot_pos(
            [1, 2, 3, 4, 5, 6], [10, 20, 30, 40, 50, 60, 70, 80, 90]
        )
        self.assertEqual(self.robot.get_pose(), [10, 20, 30, 40, 50, 60])

    def test_get_ext_axes_reads_pose_tail_not_j(self):
        self.robot.get_position = lambda: _robot_pos(
            [1, 2, 3, 4, 5, 6], [10, 20, 30, 40, 50, 60, 70, 80, 90]
        )
        self.assertEqual(self.robot.get_ext_axes(), [70, 80, 90])

    def test_get_ext_axes_none_when_pose_short(self):
        self.robot.get_position = lambda: _robot_pos([1, 2, 3, 4, 5, 6], [10, 20, 30])
        self.assertIsNone(self.robot.get_ext_axes())

    def test_get_ext_axes_none_when_no_position(self):
        self.robot.get_position = lambda: None
        self.assertIsNone(self.robot.get_ext_axes())


class MoveJointAnglesExtAxisPreservationTests(unittest.TestCase):
    def setUp(self):
        self.robot = AR4RobotV8(port="COM_TEST")
        self.sent = []
        self.robot.send_json = lambda d: self.sent.append(d)
        self.robot._wait_for_message = lambda *a, **k: {"msg": "robot_pos"}

    def test_echoes_live_ext_axes_not_zero(self):
        self.robot.get_ext_axes = lambda: [12.5, 3.0, 7.0]
        self.robot.move_joint_angles(1, 2, 3, 4, 5, 6)
        self.assertEqual(self.sent[-1]["j"], [1, 2, 3, 4, 5, 6, 12.5, 3.0, 7.0])

    def test_rejects_move_when_ext_axes_unreadable(self):
        self.robot.get_ext_axes = lambda: None
        with self.assertRaises(RuntimeError):
            self.robot.move_joint_angles(1, 2, 3, 4, 5, 6)
        self.assertEqual(self.sent, [])  # never sent a command at all


class TestLimitSwitchesTests(unittest.TestCase):
    def setUp(self):
        self.robot = AR4RobotV8(port="COM_TEST")

    def test_returns_raw_string_reply(self):
        self.robot.send_json = lambda d: None
        self.robot.read_response = lambda: " J1 = 0   J2 = 1   J3 = 0   J4 = 0   J5 = 0   J6 = 0"
        self.assertIn("J2 = 1", self.robot.test_limit_switches())


class _FakeSerial:
    def __init__(self, raw_line):
        self.is_open = True
        self._raw_line = raw_line

    def readline(self):
        return self._raw_line


class ReadLineTolerantDecodeTests(unittest.TestCase):
    """Covers the bug found investigating a real hello() crash: a
    freshly-flashed Teensy whose EEPROM identity block was never
    written by set_robot_id reads back as raw 0xFF bytes, which the
    firmware embeds directly into hello()'s JSON string fields. Those
    bytes aren't valid UTF-8, so upstream ARRobot.read_line()'s strict
    decode("utf-8") raised UnicodeDecodeError instead of letting
    hello() return cleanly (with Configured=false / an empty
    RobotModel, which tools.py's arm_initialize already checks for).
    """

    def setUp(self):
        self.robot = AR4RobotV8(port="COM_TEST")

    def test_decodes_invalid_utf8_bytes_instead_of_raising(self):
        self.robot.serial_connection = _FakeSerial(
            b'{"DriverModel":"\xff\xff\xff","Configured":false}\n'
        )
        line = self.robot.read_line()
        self.assertNotIn("\n", line)
        self.assertTrue(line.startswith('{"DriverModel":"'))

    def test_clean_ascii_line_is_unaffected(self):
        self.robot.serial_connection = _FakeSerial(b'{"msg":"hello"}\n')
        self.assertEqual(self.robot.read_line(), '{"msg":"hello"}')

    def test_raises_if_not_connected(self):
        self.robot.serial_connection = None
        with self.assertRaises(RuntimeError):
            self.robot.read_line()


class EncoderLoopModeTests(unittest.TestCase):
    def setUp(self):
        self.robot = AR4RobotV8(port="COM_TEST")
        self.sent = []
        # Exercise the real send_json() + ancestor serialization, while
        # forbidding any real serial I/O.
        self.robot.send = lambda line: self.sent.append(json.loads(line))
        self.robot.read_response = lambda: "PARAMETERS_UPDATED"
        self.robot._wait_for_message = lambda *a, **k: {"msg": "robot_pos"}
        self.robot.get_joints = lambda: [1, 2, 3, 4, 5, 6]
        self.robot.get_ext_axes = lambda: [12.5, 3.0, 7.0]
        self.defaults = Path(__file__).with_name("ar4_v8_defaults.json")

    def test_initialization_loads_open_loop_without_changing_firmware_params(self):
        config = json.loads(self.defaults.read_text())
        self.assertEqual(config["encoder_loop_mode"], "111111")
        self.assertEqual(self.robot.encoder_loop_mode, "000000")
        self.assertEqual(self.robot.update_params(self.defaults), "PARAMETERS_UPDATED")
        self.assertEqual(self.robot.encoder_loop_mode, "111111")
        self.assertEqual(self.sent[-1], {"cmd": "update_params", "params":
                                        self.robot._build_update_params_payload(config)})

    def test_all_motion_methods_send_configured_loop_mode(self):
        self.robot.update_params(self.defaults)
        self.robot.move_joint_angles(1, 2, 7, 4, 5, 6)
        self.assertEqual(self.sent[-1]["j"], [1, 2, 7, 4, 5, 6, 12.5, 3.0, 7.0])
        self.assertEqual(self.sent[-1]["loop_mode"], "111111")
        self.robot.move_ext_axes(2, 3, 4)
        self.assertEqual(self.sent[-1]["loop_mode"], "111111")
        self.robot.move_cartesian(100, 0, 200, 0, 0, 0)
        self.assertEqual(self.sent[-1]["loop_mode"], "111111")
        self.robot.move_linear(100, 0, 200, 0, 0, 0)
        self.assertEqual(self.sent[-1]["loop_mode"], "111111")
        for cmd in self.robot._ENCODER_MOTION_COMMANDS:
            with self.subTest(cmd=cmd):
                original = {"cmd": cmd}
                self.robot.send_json(original)
                self.assertEqual(self.sent[-1]["loop_mode"], "111111")
                self.assertNotIn("loop_mode", original)

    def test_stop_homing_and_status_commands_unchanged(self):
        self.robot.update_params(self.defaults)
        for cmd in ("stop", "calibrate", "calibrate_stage2", "get_position", "test_limit_switches"):
            self.robot.send_json({"cmd": cmd})
            self.assertEqual(self.sent[-1], {"cmd": cmd})

    def test_rejected_parameter_load_does_not_enable_open_loop(self):
        self.robot.read_response = lambda: "FAILED"
        self.assertEqual(self.robot.update_params(self.defaults), "UPDATE FAILED: FAILED")
        self.assertEqual(self.robot.encoder_loop_mode, "000000")

    def test_missing_and_invalid_modes(self):
        config = json.loads(self.defaults.read_text())
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "config.json"
            del config["encoder_loop_mode"]
            path.write_text(json.dumps(config))
            self.robot.update_params(path)
            self.assertEqual(self.robot.encoder_loop_mode, "000000")
            for mode in (None, 111111, "", "11111", "11111x", "1111111"):
                config["encoder_loop_mode"] = mode
                path.write_text(json.dumps(config))
                before = len(self.sent)
                with self.assertRaises(ValueError):
                    self.robot.update_params(path)
                self.assertEqual(len(self.sent), before)

    def test_mode_cannot_be_overridden_by_motion_request(self):
        with self.assertRaises(ValueError):
            self.robot.send_json({"cmd": "move_joints", "loop_mode": "111111"})
        self.robot.update_params(self.defaults)
        with self.assertRaises(ValueError):
            self.robot.send_json({"cmd": "move_joints", "loop_mode": "000000"})

    def test_encoder_dependent_position_correction_and_uncontrolled_motion_blocked(self):
        self.robot.update_params(self.defaults)
        before = len(self.sent)
        for cmd in ("correct_position", "home_position", "play_gcode_file", "play_gcode_file_steps"):
            with self.subTest(cmd=cmd), self.assertRaises(ValueError):
                self.robot.send_json({"cmd": cmd})
        self.assertEqual(len(self.sent), before)


class HomeRobotStageTests(unittest.TestCase):
    # Locks in home_robot()'s 6-stage grouping (789 / 2 / 13 / 45 / 6):
    # each calibrate() call's axis flags/offsets, and that J1+J3+J4+J5+J6
    # split into three smaller simultaneous groups rather than staying
    # one call, without changing their relative order (1 before 3, 4
    # before 5, 5 before 6 - see ar4_v8_client.py's _HOME_ORDER).
    def setUp(self):
        self.robot = AR4RobotV8(port="COM_TEST")
        self.calls = []
        self.robot.calibrate = lambda **kw: self.calls.append(kw) or {"msg": "robot_pos"}

    def test_full_sequence_with_ext_axes(self):
        self.robot.home_robot(include_ext_axes=True)
        self.assertEqual(
            [c["stage1"] for c in self.calls],
            [
                [0, 0, 0, 0, 0, 0, 0, 0, 1],
                [0, 0, 0, 0, 0, 0, 1, 1, 0],
                [0, 1, 0, 0, 0, 0, 0, 0, 0],
                [1, 0, 1, 0, 0, 0, 0, 0, 0],
                [0, 0, 0, 1, 1, 0, 0, 0, 0],
                [0, 0, 0, 0, 0, 1, 0, 0, 0],
            ],
        )
        self.assertEqual(self.calls[3]["offsets"][0], 12.0)
        self.assertTrue(all(o == 0 for i, o in enumerate(self.calls[3]["offsets"]) if i != 0))
        for call in self.calls[:3] + self.calls[4:]:
            self.assertEqual(call["offsets"], [0] * 9)

    def test_skips_j9_j7_j8_without_ext_axes(self):
        self.robot.home_robot(include_ext_axes=False)
        self.assertEqual(len(self.calls), 4)
        self.assertEqual(
            [c["stage1"] for c in self.calls],
            [
                [0, 1, 0, 0, 0, 0, 0, 0, 0],
                [1, 0, 1, 0, 0, 0, 0, 0, 0],
                [0, 0, 0, 1, 1, 0, 0, 0, 0],
                [0, 0, 0, 0, 0, 1, 0, 0, 0],
            ],
        )

    def test_stops_after_first_error(self):
        results = iter([{"msg": "robot_pos"}, {"msg": "error", "data": "limit switch not found"}])
        self.robot.calibrate = lambda **kw: next(results)
        stages = self.robot.home_robot(include_ext_axes=True)
        self.assertEqual([s["stage"] for s in stages], ["home_j9", "home_j7_j8"])
        self.assertEqual(stages[-1]["reply"]["msg"], "error")

    def test_stage_names_in_order(self):
        stages = self.robot.home_robot(include_ext_axes=True)
        self.assertEqual(
            [s["stage"] for s in stages],
            ["home_j9", "home_j7_j8", "home_j2", "home_j1_j3", "home_j4_j5", "home_j6"],
        )


if __name__ == "__main__":
    unittest.main()
