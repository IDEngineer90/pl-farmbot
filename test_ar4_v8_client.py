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

import unittest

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


if __name__ == "__main__":
    unittest.main()
