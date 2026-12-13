# timed_drive.py
#
# Deterministic local controller for ONE continuous drive request spanning
# up to a fixed maximum duration, so the Hermes agent can make a single
# platform_drive_timed tool call instead of chaining several platform_drive
# calls and adding up their (possibly overlapping) durations itself - see
# motion_log.jsonl evidence that led to this: requested durations like
# "5+5+1=11s" didn't match the actual ~6.77s of scheduled movement, because
# addition double-counts overlap between renewed pulses. This controller
# tracks one absolute time.monotonic() deadline instead, computed once up
# front, and repeatedly renews an underlying DrivePulse well before each
# individual pulse's own cap expires - entirely independent of how fast (or
# slow) whatever asked for it can respond.
#
# Split out, like drive_pulse.py/obstacle_stop.py, so it's unit-testable
# without a camera/Arduino attached - PL3.7.py itself can't be imported
# standalone (opens the real serial port and blocks on root.mainloop() at
# module level).

import threading
import time


class TimedDrive:
    """Single-use: start() may only be called once per instance - make a
    new TimedDrive for each platform_drive_timed request, so a stale
    instance can never be restarted after it stops.

    renew_fn(code, duration_s): renews the underlying bounded pulse (e.g.
      DrivePulse.renew) - called repeatedly, well before each pulse's own
      cap expires.
    stop_fn(): stops movement outright - called exactly once, whenever this
      controller's loop ends, whatever the reason.
    is_safe_fn() -> bool: checked every cycle; False ends the loop (mode
      changed, maintenance engaged, obstacle tripped, connection lost,
      etc. - whatever the caller wants this to mean). A missed/failed
      renewal is handled the same way: the loop ending always calls
      stop_fn() and never restarts movement on its own.
    pulse_s: the underlying bounded-pulse length to renew with (normally
      the bridge's own max, e.g. BRIDGE_MAX_PULSE_S) - clamped down for the
      final cycle so the last renewal never asks for more than what's
      actually left before the absolute deadline.
    renew_interval_s: how often to renew - must be comfortably less than
      pulse_s so a renewal always lands well before the previous pulse's
      deadline (e.g. pulse_s=5.0, renew_interval_s=2.0 leaves 3s margin).
    """

    def __init__(self, renew_fn, stop_fn, is_safe_fn,
                 pulse_s, renew_interval_s):
        self._renew_fn = renew_fn
        self._stop_fn = stop_fn
        self._is_safe_fn = is_safe_fn
        self.pulse_s = pulse_s
        self.renew_interval_s = renew_interval_s
        self._cancel_event = threading.Event()
        self._thread = None
        self._started = False
        self.stop_reason = None  # set just before stop_fn() - "deadline"/"unsafe"/"canceled"

    def start(self, code, total_duration_s):
        if self._started:
            raise RuntimeError("TimedDrive instances are single-use - create a new one per request")
        self._started = True
        self._thread = threading.Thread(
            target=self._run, args=(code, total_duration_s), daemon=True
        )
        self._thread.start()

    def _run(self, code, total_duration_s):
        deadline = time.monotonic() + total_duration_s
        reason = "deadline"
        while True:
            if self._cancel_event.is_set():
                reason = "canceled"
                break
            if not self._is_safe_fn():
                reason = "unsafe"
                break
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                reason = "deadline"
                break
            self._renew_fn(code, min(self.pulse_s, remaining))
            wait_s = min(self.renew_interval_s, remaining)
            if self._cancel_event.wait(timeout=wait_s):
                reason = "canceled"
                break
        self.stop_reason = reason
        self._stop_fn()

    def cancel(self):
        """Ends the loop at its next check and guarantees stop_fn() runs -
        for platform_stop/robot_stop/maintenance mode/mode changes to cut
        a timed drive short. Safe to call from any thread, any time,
        including after the controller already finished on its own."""
        self._cancel_event.set()

    def join(self, timeout=None):
        if self._thread is not None:
            self._thread.join(timeout=timeout)

    def is_alive(self):
        return self._thread is not None and self._thread.is_alive()
