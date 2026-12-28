# arduino_watchdog.py
# Compact W/C watchdog telemetry, with explicit legacy JSON compatibility.
import json


def watchdog_query(protocol="compact"):
    if protocol == "compact":
        return b"W\n"
    if protocol == "json":
        return b'{"cmd":"get_status"}\n'
    raise ValueError("unknown watchdog protocol")


def watchdog_clear(protocol="compact"):
    if protocol == "compact":
        return b"C\n"
    if protocol == "json":
        return b'{"cmd":"clear_watchdog"}\n'
    raise ValueError("unknown watchdog protocol")


def parse_watchdog_status(status_line):
    """Return True/False for a valid reply, None for missing/invalid data."""
    if not isinstance(status_line, str):
        return None
    line = status_line.strip()
    if line == "W1":
        return True
    if line == "W0":
        return False
    try:
        status = json.loads(line)
    except (ValueError, TypeError):
        return None
    if not isinstance(status, dict):
        return None
    value = status.get("watchdog_tripped")
    return value if isinstance(value, bool) else None


def check_watchdog_status(status_line):
    """Compatibility helper: True only for an explicitly reported trip."""
    return parse_watchdog_status(status_line) is True
