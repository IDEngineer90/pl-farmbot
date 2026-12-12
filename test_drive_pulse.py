# test_drive_pulse.py - unit tests for drive_pulse.DrivePulse, the
# renewable (not accumulating) drive-pulse deadline used by PL3.7.py's
# HTTP control bridge "drive" command. No real hardware/serial/Tk/camera
# involved - send()/stop() are plain recording fakes, same spirit as
# test_arm_initialize.py's FakeArm.

import threading
import time
import unittest

from drive_pulse import DrivePulse


class DrivePulseTests(unittest.TestCase):
    def setUp(self):
        self.sent = []
        self.stop_count = 0
        self.stop_event = threading.Event()

    def _send(self, code):
        self.sent.append(code)

    def _stop(self):
        self.stop_count += 1
        self.stop_event.set()

    def test_renew_sends_code_and_caps_duration(self):
        pulse = DrivePulse(self._send, self._stop, max_duration_s=5.0)
        duration = pulse.renew("F", 100.0)
        self.assertEqual(duration, 5.0)
        self.assertEqual(self.sent, ["F"])
        pulse.cancel()

    def test_renew_within_cap_uses_requested_duration(self):
        pulse = DrivePulse(self._send, self._stop, max_duration_s=5.0)
        duration = pulse.renew("F", 1.5)
        self.assertEqual(duration, 1.5)
        pulse.cancel()

    def test_expiration_calls_stop_after_duration(self):
        pulse = DrivePulse(self._send, self._stop, max_duration_s=5.0)
        pulse.renew("F", 0.05)
        self.assertTrue(self.stop_event.wait(timeout=1.0))
        self.assertEqual(self.stop_count, 1)

    def test_renewal_does_not_accumulate_duration(self):
        """A second renew() while the first is still pending must NOT add
        its duration on top of what was left - the deadline slides to
        now + requested, it never queues/stacks."""
        pulse = DrivePulse(self._send, self._stop, max_duration_s=5.0)
        pulse.renew("F", 5.0)
        time.sleep(0.05)
        before = pulse.deadline
        pulse.renew("F", 5.0)
        after = pulse.deadline
        # If this were additive, `after` would be ~5s past `before`.
        # Renewal should instead land very close to `before` (both are
        # "now + 5", just at two slightly different "now"s).
        self.assertLess(after - before, 1.0)
        pulse.cancel()

    def test_renewal_cancels_old_timer_so_it_cannot_stop_early(self):
        pulse = DrivePulse(self._send, self._stop, max_duration_s=5.0)
        pulse.renew("F", 0.05)
        time.sleep(0.02)
        pulse.renew("F", 0.3)  # renew before the first timer would have fired
        # The first timer's deadline has passed, but it must not have
        # fired a stop() - the renewal replaced it.
        time.sleep(0.08)
        self.assertEqual(self.stop_count, 0)
        pulse.cancel()

    def test_stale_timer_fire_is_a_no_op_if_deadline_moved(self):
        """Directly exercises the race _on_timer_fire guards against: an
        old timer's callback starting to run just as a renew() was about
        to cancel it. Simulated by calling _on_timer_fire with a stale
        deadline after a real renewal has moved pulse.deadline forward."""
        pulse = DrivePulse(self._send, self._stop, max_duration_s=5.0)
        pulse.renew("F", 10.0)
        stale_deadline = pulse.deadline
        time.sleep(0.01)  # ensure the next renew() lands on a measurably later monotonic tick
        pulse.renew("F", 10.0)  # moves pulse.deadline forward
        self.assertNotEqual(pulse.deadline, stale_deadline)

        pulse._on_timer_fire(stale_deadline)  # the "late" old timer firing
        self.assertEqual(self.stop_count, 0)
        pulse.cancel()

    def test_cancel_prevents_pending_stop(self):
        pulse = DrivePulse(self._send, self._stop, max_duration_s=5.0)
        pulse.renew("F", 0.05)
        pulse.cancel()
        time.sleep(0.15)
        self.assertEqual(self.stop_count, 0)
        self.assertEqual(pulse.deadline, 0.0)

    def test_cancel_without_a_pending_pulse_is_a_no_op(self):
        pulse = DrivePulse(self._send, self._stop, max_duration_s=5.0)
        pulse.cancel()  # must not raise
        self.assertEqual(self.stop_count, 0)

    def test_concurrent_renewals_are_thread_safe(self):
        """Many threads hammering renew() at once must leave exactly one
        live timer behind (no crash, no leaked timers still able to fire
        a stray stop() later), and must eventually actually stop."""
        pulse = DrivePulse(self._send, self._stop, max_duration_s=0.2)

        def hammer():
            for _ in range(50):
                pulse.renew("F", 0.2)

        threads = [threading.Thread(target=hammer) for _ in range(8)]
        for t in threads:
            t.start()
        for t in threads:
            t.join()

        self.assertTrue(self.stop_event.wait(timeout=2.0))
        time.sleep(0.3)  # let any stray timers (there should be none) settle
        self.assertEqual(self.stop_count, 1)


if __name__ == "__main__":
    unittest.main()
