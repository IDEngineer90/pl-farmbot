# test_timed_drive.py - unit tests for timed_drive.TimedDrive, the
# deterministic local controller behind the platform_drive_timed Hermes
# tool. Uses small real-time durations (not mocked time) since the class
# itself calls time.monotonic()/threading.Event.wait() directly - keeps
# every test comfortably under a second while preserving the same
# pulse_s/renew_interval_s/total_duration_s ratios a real call would use.

import threading
import time
import unittest

from timed_drive import TimedDrive


class _Recorder:
    def __init__(self, is_safe=True):
        self.renew_calls = []   # [(code, duration_s), ...]
        self.stop_calls = 0
        self._safe = is_safe
        self._lock = threading.Lock()

    def renew_fn(self, code, duration_s):
        with self._lock:
            self.renew_calls.append((code, duration_s))

    def stop_fn(self):
        with self._lock:
            self.stop_calls += 1

    def is_safe_fn(self):
        with self._lock:
            return self._safe

    def set_safe(self, value):
        with self._lock:
            self._safe = value


class TimedDriveTests(unittest.TestCase):
    def test_runs_to_deadline_with_regular_renewals_and_one_stop(self):
        rec = _Recorder()
        d = TimedDrive(rec.renew_fn, rec.stop_fn, rec.is_safe_fn,
                        pulse_s=0.15, renew_interval_s=0.05)
        d.start("F", total_duration_s=0.3)
        d.join(timeout=2.0)

        self.assertFalse(d.is_alive())
        self.assertEqual(rec.stop_calls, 1)
        self.assertGreaterEqual(len(rec.renew_calls), 2)
        self.assertTrue(all(code == "F" for code, _ in rec.renew_calls))
        self.assertEqual(d.stop_reason, "deadline")

    def test_final_renewal_is_clamped_to_remaining_time_not_pulse_s(self):
        rec = _Recorder()
        # pulse_s bigger than the whole request - every renewal (including
        # the first) must be clamped down to what's actually left.
        d = TimedDrive(rec.renew_fn, rec.stop_fn, rec.is_safe_fn,
                        pulse_s=5.0, renew_interval_s=0.05)
        d.start("F", total_duration_s=0.2)
        d.join(timeout=2.0)

        self.assertTrue(all(duration <= 0.2 + 1e-6 for _, duration in rec.renew_calls))
        self.assertEqual(rec.stop_calls, 1)

    def test_cancel_stops_immediately_and_marks_reason(self):
        rec = _Recorder()
        d = TimedDrive(rec.renew_fn, rec.stop_fn, rec.is_safe_fn,
                        pulse_s=0.15, renew_interval_s=0.05)
        d.start("B", total_duration_s=5.0)
        time.sleep(0.08)
        d.cancel()
        d.join(timeout=2.0)

        self.assertEqual(rec.stop_calls, 1)
        self.assertEqual(d.stop_reason, "canceled")
        # Cancelling again after it already finished must not call stop_fn() twice.
        d.cancel()
        self.assertEqual(rec.stop_calls, 1)

    def test_is_safe_fn_returning_false_stops_and_marks_reason(self):
        rec = _Recorder(is_safe=True)
        d = TimedDrive(rec.renew_fn, rec.stop_fn, rec.is_safe_fn,
                        pulse_s=0.15, renew_interval_s=0.05)
        d.start("L", total_duration_s=5.0)
        time.sleep(0.08)
        rec.set_safe(False)
        d.join(timeout=2.0)

        self.assertEqual(rec.stop_calls, 1)
        self.assertEqual(d.stop_reason, "unsafe")

    def test_single_use_rejects_a_second_start(self):
        rec = _Recorder()
        d = TimedDrive(rec.renew_fn, rec.stop_fn, rec.is_safe_fn,
                        pulse_s=0.1, renew_interval_s=0.05)
        d.start("F", total_duration_s=0.1)
        with self.assertRaises(RuntimeError):
            d.start("F", total_duration_s=0.1)
        d.join(timeout=2.0)

    def test_a_missed_renewal_stops_and_does_not_auto_restart(self):
        # Simulates "is_safe_fn flips false mid-run and stays false" - the
        # loop must end at that point and never resume movement on its own.
        rec = _Recorder(is_safe=True)
        d = TimedDrive(rec.renew_fn, rec.stop_fn, rec.is_safe_fn,
                        pulse_s=0.1, renew_interval_s=0.03)
        d.start("R", total_duration_s=5.0)
        time.sleep(0.05)
        rec.set_safe(False)
        d.join(timeout=2.0)
        calls_at_stop = len(rec.renew_calls)

        time.sleep(0.2)  # give it a chance to wrongly resume, if it would

        self.assertEqual(rec.stop_calls, 1)
        self.assertEqual(len(rec.renew_calls), calls_at_stop)
        self.assertFalse(d.is_alive())


if __name__ == "__main__":
    unittest.main()
