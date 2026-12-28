"""slip_stall.py - encoder-free slip/stall detector from pose residual.

Without wheel encoders the controller cannot see missed steps or wheel slip
directly. Substitute: compare commanded displacement against observed pose
change over a window. Sustained "commanded motion but little observed motion"
trips. Pure, no hardware imports (drive_pulse.py pattern).

Honest limits: needs a pose source; slow (bounded by localization rate, not a
fast stall guard); cannot distinguish slip from stall; translation only, so a
stalled turn-in-place is NOT caught here.
"""

import math

OK, TRIP, UNKNOWN = "ok", "slip_stall", "unknown"


class SlipStallDetector:
    def __init__(self, *, window_s=1.5, expect_gain=0.5, min_expect_m=0.05):
        self.window_s = window_s
        self.expect_gain = expect_gain
        self.min_expect_m = min_expect_m
        self.tripped = False
        self._reset()

    def _reset(self):
        self._t0 = self._last_t = self._last_xy = None
        self._expected = self._observed = 0.0

    def update(self, now, cmd_v, pose_xy):
        if self.tripped:
            return TRIP
        if pose_xy is None:
            self._reset()
            return UNKNOWN
        if self._t0 is None:
            self._t0 = self._last_t = now
            self._last_xy = pose_xy
            return OK
        dt = max(0.0, now - self._last_t)
        self._expected += abs(cmd_v) * dt
        self._observed += math.hypot(pose_xy[0] - self._last_xy[0], pose_xy[1] - self._last_xy[1])
        self._last_t, self._last_xy = now, pose_xy
        if now - self._t0 >= self.window_s:
            trip = (
                self._expected >= self.min_expect_m
                and self._observed < self.expect_gain * self._expected
            )
            self._reset()
            if trip:
                self.tripped = True
                return TRIP
        return OK
