# drive_pulse.py
#
# Renewable drive-pulse deadline tracking for PL3.7.py's HTTP control
# bridge "drive" command. Split out into its own module - no
# pyrealsense2/cv2/tkinter/serial import, no module-level hardware
# access - purely so this logic can be unit tested (test_drive_pulse.py)
# without a camera or a real Arduino attached; PL3.7.py itself can't be
# imported standalone for that (it opens the real serial port and blocks
# on root.mainloop() at module level).
#
# Every drive request is still a bounded pulse, never "drive until told
# otherwise": a request arriving while a previous pulse's stop timer is
# still pending RENEWS (slides) the deadline forward from now, it does
# NOT accumulate/queue on top of whatever was already left. So a steady
# stream of requests (e.g. a UI button held down, re-sent every second)
# reads as one continuous move, but the robot always stops within
# max_duration_s of the last request actually received, never later -
# even under a continuous flood of renewals, unlike an additive model
# where unbroken back-to-back requests could push the deadline
# arbitrarily far into the future.

import threading
import time


class DrivePulse:
    """send(code)/stop() are PL3.7.py's own module-level functions
    (already serialize all serial writes through its own lock) - this
    class only owns the renew/cancel bookkeeping around them, not the
    serial connection itself."""

    def __init__(self, send, stop, max_duration_s, *, lock=None):
        self._send = send
        self._stop = stop
        self.max_duration_s = max_duration_s
        self._lock = lock if lock is not None else threading.RLock()
        self._timer = None
        self.deadline = 0.0  # time.monotonic() value this pulse should stop at; 0.0 = none in flight

    def renew(self, code, requested_duration_s):
        """Send `code` and (re)schedule the stop at now + requested_duration_s
        (clamped to max_duration_s), canceling whatever timer was already
        pending so it can't stop this renewed command early. Returns the
        actual (clamped) duration used."""
        duration = min(max(0.0, requested_duration_s), self.max_duration_s)
        with self._lock:
            if self._timer is not None:
                self._timer.cancel()
            self._send(code)
            self.deadline = time.monotonic() + duration
            expected_deadline = self.deadline
            self._timer = threading.Timer(duration, self._on_timer_fire, args=(expected_deadline,))
            self._timer.start()
        return duration

    def _on_timer_fire(self, expected_deadline):
        # cancel() only prevents a timer that hasn't started running yet -
        # if an old timer's thread had already started (lost the race with
        # a renew() that was about to cancel it), it would otherwise still
        # call stop() here even though a newer renew() has since moved the
        # deadline further out. Only actually stop if this timer's
        # deadline is still the current one.
        with self._lock:
            if self.deadline != expected_deadline:
                return
            self.deadline = 0.0
            self._timer = None
            self._stop()

    def cancel(self):
        """Drop any pending renewal - called on an explicit stop command
        and when entering maintenance mode, so a stale deadline can't
        carry over and extend/resume movement later."""
        with self._lock:
            if self._timer is not None:
                self._timer.cancel()
                self._timer = None
            self.deadline = 0.0
