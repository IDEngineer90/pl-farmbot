# fault_log.py
# Shared, append-only fault/anomaly log - written to by battery_monitor.py
# (electrical/BMS anomalies, BLE comms drops, inferred mechanical
# resistance) and by PL3.7.py/rover_control (platform and arm comms
# errors), read by hermes_plugin/robot_power's robot_get_fault_history.
# Deliberately a flat JSONL file like history/events.jsonl, not a
# database - this project's existing convention for "permanent, append-
# only, never auto-pruned" records.

import json
import os
import time

_DIR = os.path.dirname(os.path.abspath(__file__))
FAULT_LOG_FILE = os.path.join(_DIR, "fault_log.jsonl")

# Free-form but kept to this set so robot_get_fault_history's category
# filter means the same thing everywhere it's written from.
CATEGORIES = (
    "battery_electrical",     # voltage/temperature outside safe bounds, BMS-reported
    "battery_comms",          # BLE connection drop/timeout talking to the battery
    "platform_comms",         # PL3.7.py <-> base Arduino serial errors
    "arm_comms",              # rover_control <-> Teensy serial errors
    "possible_mechanical_resistance",  # inferred: a motion pulse drew well above its own historical baseline power
)


def log_fault(category, detail, **extra):
    """Append one fault record. Never raises - a logging failure must
    not take down whatever caller is reporting the actual fault."""
    try:
        record = {"ts": time.time(), "category": category, "detail": detail, **extra}
        with open(FAULT_LOG_FILE, "a") as f:
            f.write(json.dumps(record) + "\n")
    except Exception:
        pass


def read_recent_faults(since_ts=None, category=None, limit=50):
    """Returns the most recent matching fault records, newest first.
    Reads the whole file - fine at this log's expected size (fault
    events, not every sensor reading); revisit if it ever grows large
    enough for that to matter."""
    if not os.path.isfile(FAULT_LOG_FILE):
        return []
    records = []
    with open(FAULT_LOG_FILE) as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            try:
                record = json.loads(line)
            except json.JSONDecodeError:
                continue
            if since_ts is not None and record.get("ts", 0) < since_ts:
                continue
            if category is not None and record.get("category") != category:
                continue
            records.append(record)
    records.sort(key=lambda r: r.get("ts", 0), reverse=True)
    return records[:limit]
