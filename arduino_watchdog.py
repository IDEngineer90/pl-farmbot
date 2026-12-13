# arduino_watchdog.py
#
# Pure parsing/decision logic for PL3.7.py's base-Arduino comms-watchdog
# poll - split out, like drive_pulse.py and obstacle_stop.py, purely so
# it's unit-testable without a camera or a real Arduino attached.
#
# Requires the base Arduino to be running IDGPMotorAccelWithDigger_v2.ino
# (adds the JSON get_status/clear_watchdog commands) - the original
# single-letter-only sketch has no way to report this at all. Against
# v1, polling simply never detects a trip (the JSON get_status query is
# unrecognized noise to it, so no reply ever comes back) - harmless, not
# an error.

import json


def check_watchdog_status(status_line):
    """Given a raw reply line to {"cmd":"get_status"}, return True if it
    reports watchdog_tripped - False on anything unparseable (including
    an empty/timed-out read, or valid JSON that isn't an object), never
    raises."""
    try:
        status = json.loads(status_line)
    except (ValueError, TypeError):
        return False
    if not isinstance(status, dict):
        return False
    return bool(status.get("watchdog_tripped"))
