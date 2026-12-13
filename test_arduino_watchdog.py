# test_arduino_watchdog.py - unit tests for
# arduino_watchdog.check_watchdog_status, the pure parsing/decision logic
# behind PL3.7.py's base-Arduino comms-watchdog poll.

import unittest

from arduino_watchdog import check_watchdog_status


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


if __name__ == "__main__":
    unittest.main()
