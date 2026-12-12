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
