# test_arduino_watchdog.py - unit tests for
# arduino_watchdog.check_watchdog_status, the pure parsing/decision logic
# behind PL3.7.py's base-Arduino comms-watchdog poll.

import unittest

from arduino_watchdog import (check_watchdog_status, parse_watchdog_status,
                              watchdog_query, watchdog_clear)


class CheckWatchdogStatusTests(unittest.TestCase):
    def test_tripped_true(self):
        self.assertTrue(check_watchdog_status('{"msg":"status","watchdog_tripped":true}'))

    def test_tripped_false(self):
        self.assertFalse(check_watchdog_status('{"msg":"status","watchdog_tripped":false}'))

    def test_missing_field_is_false(self):
        self.assertFalse(check_watchdog_status('{"msg":"status"}'))

    def test_empty_line_is_false(self):
        # What a timed-out arduino.readline() actually returns once decoded.
        self.assertFalse(check_watchdog_status(""))

    def test_malformed_json_is_false(self):
        self.assertFalse(check_watchdog_status("not json at all"))

    def test_non_object_json_is_false(self):
        self.assertFalse(check_watchdog_status("[1, 2, 3]"))

    def test_none_input_is_false(self):
        self.assertFalse(check_watchdog_status(None))


class CompactWatchdogTests(unittest.TestCase):
    def test_wire_commands(self):
        self.assertEqual(watchdog_query(), b"W\n")
        self.assertEqual(watchdog_clear(), b"C\n")
        self.assertEqual(watchdog_query("json"), b'{"cmd":"get_status"}\n')
        self.assertEqual(watchdog_clear("json"), b'{"cmd":"clear_watchdog"}\n')

    def test_compact_replies(self):
        self.assertIs(parse_watchdog_status("W1"), True)
        self.assertIs(parse_watchdog_status("W0\r\n"), False)
        self.assertTrue(check_watchdog_status("W1"))

    def test_invalid_is_not_healthy(self):
        for line in ("", "W", "W2", "W10", None, '{"watchdog_tripped":"false"}'):
            self.assertIsNone(parse_watchdog_status(line))

    def test_bad_protocol(self):
        with self.assertRaises(ValueError):
            watchdog_query("unknown")


if __name__ == "__main__":
    unittest.main()
