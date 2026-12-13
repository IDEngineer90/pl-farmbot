# obstacle_stop.py
#
# Single source of truth for PL3.7.py's "something is too close" tripwire -
# used by both autonomous_loop()'s AUTO-mode avoid/rejoin state machine and
# visualization_tick()'s mode-independent check (manual driving, bridge
# "drive" pulses, keyboard - anything that isn't AUTO navigation), so the
# two can't drift out of sync with each other. Split out, like
# drive_pulse.py, purely so it's unit-testable without a camera attached -
# PL3.7.py itself can't be imported standalone (opens the real serial port
# and blocks on root.mainloop() at module level).


def should_emergency_stop(center_dist, closest_roi, stop_distance):
    return min(center_dist, closest_roi) < stop_distance


def is_frame_stale(frame_ts, now, max_age_s):
    """True if the last depth frame is missing or too old to trust - a
    stalled camera feed (disconnect, pipeline hang, dead capture thread)
    would otherwise leave the obstacle tripwire evaluating the same old
    frame forever, with no indication anything is wrong."""
    return frame_ts is None or (now - frame_ts) > max_age_s


class ObstacleDebouncer:
    """Requires should_emergency_stop() to read True for several
    consecutive ticks before actually calling for a stop. camera_sections_4
    (PL3.7.py) takes the MINIMUM valid pixel in each zone to get a distance -
    a single stray noisy/near-zero pixel in one depth frame is enough to
    trip should_emergency_stop() on its own, and visualization_tick() calls
    it on every ~33ms frame with no persistence check. Without this, one
    noisy frame stops the robot and cancels its drive pulse outright. At 3
    consecutive ticks (~100ms at 33ms/tick) a real obstacle still trips this
    far faster than human reaction time, but a single-frame glitch does
    not."""

    def __init__(self, required_consecutive_hits):
        self.required_consecutive_hits = required_consecutive_hits
        self._streak = 0

    def update(self, is_too_close):
        """Feed in this tick's should_emergency_stop() result. Returns True
        only once is_too_close has been true for required_consecutive_hits
        calls in a row; any False reading resets the streak."""
        if is_too_close:
            self._streak += 1
        else:
            self._streak = 0
        return self._streak >= self.required_consecutive_hits
