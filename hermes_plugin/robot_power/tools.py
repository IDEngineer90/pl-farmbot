# tools.py - handler implementations for robot_power's tools.
#
# Pure readers of files battery_monitor.py (runs on its own daemon
# thread inside PL3.7.py's own process - see its own header for why
# it's not a Hermes plugin itself) and PL3.7.py write: battery_state.json,
# seedling_energy_log.jsonl,
# fault_log.jsonl. This plugin never opens Bluetooth or touches hardware
# directly - "No AI calls are needed for measurement or logging", only
# for reading the result and deciding what to do about it.
#
# Every handler follows Hermes's contract: def handler(args, **kw) -> str,
# returns a JSON string, never raises - errors come back as {"error": "..."}.

import json
import os
import statistics
import sys
import time

_PROJECT_DIR = os.environ.get("ROVER_PROJECT_DIR")
if _PROJECT_DIR and _PROJECT_DIR not in sys.path:
    sys.path.insert(0, _PROJECT_DIR)

from fault_log import read_recent_faults  # noqa: E402

STATE_FILE = os.path.join(_PROJECT_DIR, "battery_state.json") if _PROJECT_DIR else "battery_state.json"
SEEDLING_ENERGY_LOG_FILE = os.path.join(_PROJECT_DIR, "seedling_energy_log.jsonl") if _PROJECT_DIR else "seedling_energy_log.jsonl"

# ~10x battery_monitor.py's own POLL_INTERVAL_S (3.0s) - a reading older
# than this is treated as missing, not current, per this feature's whole
# design point: "Missing Bluetooth data should be reported as stale, not
# treated as a current reading."
STALE_THRESHOLD_S = 30.0

# User-chosen policy (not Wh-based, not GPS/distance-based - the latter
# would need platform_get_gps to be live, which it currently isn't, see
# robot_get_motion_health's energy_per_metre_wh note below): always keep
# this much state-of-charge in reserve so the robot can get back to the
# charging dock regardless of how far away it actually is.
RESERVE_SOC_PERCENT = float(os.environ.get("BATTERY_RESERVE_SOC_PERCENT", "20.0"))


def _error(message):
    return json.dumps({"error": message})


def _ok(data):
    return json.dumps(data)


def _load_state():
    try:
        with open(STATE_FILE) as f:
            return json.load(f)
    except Exception:
        return None


def _reading_age_s(state):
    return time.time() - state.get("last_reading_ts", 0)


def _battery_status_dict(state):
    age_s = _reading_age_s(state)
    stale = age_s > STALE_THRESHOLD_S
    return {
        "soc_percent": state.get("soc_percent"),
        "voltage_v": state.get("voltage_v"),
        "current_a": state.get("current_a"),
        "power_w": state.get("power_w"),
        "cell_temp_c": state.get("cell_temp_c"),
        "bms_temp_c": state.get("bms_temp_c"),
        "charge_state": state.get("charge_state"),
        "reading_age_s": round(age_s, 1),
        "stale": stale,
        "note": (
            "stale=true means this is a LAST-KNOWN reading, not a current "
            "one (e.g. the BLE connection to the battery dropped) - treat "
            "it as missing/unreliable data, not as the battery's actual "
            "state right now."
        ) if stale else None,
    }


def robot_get_battery_status(args, **kw):
    state = _load_state()
    if state is None or "last_reading_ts" not in state:
        return _error(
            "no battery readings on file - battery_monitor.py may not be "
            "running, or hasn't completed a first successful read yet"
        )
    return _ok(_battery_status_dict(state))


def _energy_usage_dict(state, scope):
    if scope == "today":
        return {"scope": "today", "wh_consumed": state.get("today_wh_consumed"), "since": state.get("today_date")}
    if scope == "mission":
        return {"scope": "mission", "wh_consumed": state.get("mission_wh_consumed"), "since": state.get("mission_energy_reset_ts")}

    # scope == "per_seedling"
    entries = []
    if os.path.isfile(SEEDLING_ENERGY_LOG_FILE):
        with open(SEEDLING_ENERGY_LOG_FILE) as f:
            for line in f:
                line = line.strip()
                if not line:
                    continue
                try:
                    entries.append(json.loads(line))
                except json.JSONDecodeError:
                    continue
    wh_values = [e["wh_consumed"] for e in entries if "wh_consumed" in e]
    return {
        "scope": "per_seedling",
        "seedling_count": len(entries),
        "average_wh_per_seedling": round(statistics.mean(wh_values), 2) if wh_values else None,
        "recent": entries[-10:],
    }


def robot_get_energy_usage(args, **kw):
    scope = args.get("scope", "today")
    if scope not in ("today", "mission", "per_seedling"):
        return _error("scope must be 'today', 'mission', or 'per_seedling'")

    state = _load_state()
    if state is None:
        return _error("no battery data on file - battery_monitor.py may not be running")

    result = _energy_usage_dict(state, scope)
    if scope != "per_seedling":
        age_s = _reading_age_s(state)
        result["reading_age_s"] = round(age_s, 1)
        result["stale"] = age_s > STALE_THRESHOLD_S
    return _ok(result)


def _estimate_runtime_dict(state):
    age_s = _reading_age_s(state)
    if age_s > STALE_THRESHOLD_S:
        return None, (
            f"last battery reading is {age_s:.0f}s old (stale, threshold "
            f"{STALE_THRESHOLD_S}s) - refusing to estimate runtime from "
            f"data this old rather than quietly guessing"
        )

    soc = state.get("soc_percent")
    capacity_ah = state.get("capacity_ah")
    current_a = state.get("current_a")
    if None in (soc, capacity_ah, current_a):
        return None, "incomplete battery reading - cannot estimate runtime"

    if current_a >= 0:
        return {
            "estimated_minutes_remaining": None,
            "reason": "not currently discharging (idle or charging) - no discharge rate to project from",
            "soc_percent": soc,
            "reserve_soc_percent": RESERVE_SOC_PERCENT,
        }, None

    usable_percent = max(soc - RESERVE_SOC_PERCENT, 0.0)
    usable_ah = capacity_ah * (usable_percent / 100.0)
    discharge_a = abs(current_a)
    minutes_remaining = (usable_ah / discharge_a) * 60.0 if discharge_a > 0 else None

    reserve_reached = soc <= RESERVE_SOC_PERCENT
    result = {
        "estimated_minutes_remaining": round(minutes_remaining, 1) if minutes_remaining is not None else None,
        "soc_percent": soc,
        "reserve_soc_percent": RESERVE_SOC_PERCENT,
        "reserve_reached": reserve_reached,
        "basis": "instantaneous current draw, not an average - noisy if load varies pulse to pulse",
    }
    if reserve_reached:
        result["notice_to_user"] = (
            f"Battery is at {soc:.0f}% state of charge, at or below the "
            f"{RESERVE_SOC_PERCENT:.0f}% return reserve - tell the user "
            f"now and return to charge rather than continuing to plant."
        )
    return result, None


def robot_estimate_runtime(args, **kw):
    state = _load_state()
    if state is None or "last_reading_ts" not in state:
        return _error("no battery data on file - battery_monitor.py may not be running")
    result, error = _estimate_runtime_dict(state)
    if error:
        return _error(error)
    return _ok(result)


def robot_get_power_status(args, **kw):
    """One-call dashboard combining battery status + today/mission energy
    + runtime estimate - for a single decision point ("should I keep
    planting or go charge"), not a replacement for the more granular
    robot_get_battery_status/robot_get_energy_usage/robot_estimate_runtime,
    which stay useful on their own for a specific question."""
    state = _load_state()
    if state is None or "last_reading_ts" not in state:
        return _error(
            "no battery readings on file - battery_monitor.py may not be "
            "running, or hasn't completed a first successful read yet"
        )

    runtime, runtime_error = _estimate_runtime_dict(state)
    return _ok({
        "battery": _battery_status_dict(state),
        "energy_today_wh": state.get("today_wh_consumed"),
        "energy_mission_wh": state.get("mission_wh_consumed"),
        "runtime": runtime,
        "runtime_unavailable_reason": runtime_error,
    })


def robot_get_motion_health(args, **kw):
    state = _load_state()
    if state is None:
        return _error("no battery data on file - battery_monitor.py may not be running")

    entries = []
    if os.path.isfile(SEEDLING_ENERGY_LOG_FILE):
        with open(SEEDLING_ENERGY_LOG_FILE) as f:
            for line in f:
                line = line.strip()
                if line:
                    try:
                        entries.append(json.loads(line))
                    except json.JSONDecodeError:
                        pass

    trend = None
    if len(entries) >= 6:
        half = len(entries) // 2
        earlier = [e["wh_consumed"] for e in entries[:half] if "wh_consumed" in e]
        recent = [e["wh_consumed"] for e in entries[half:] if "wh_consumed" in e]
        if earlier and recent:
            earlier_avg, recent_avg = statistics.mean(earlier), statistics.mean(recent)
            trend = {
                "earlier_avg_wh_per_seedling": round(earlier_avg, 2),
                "recent_avg_wh_per_seedling": round(recent_avg, 2),
                "increasing": recent_avg > earlier_avg * 1.15,
            }

    pulse_baselines = state.get("pulse_baselines", {})
    pulse_summary = {
        key: {"median_power_w": round(statistics.median(values), 1), "sample_count": len(values)}
        for key, values in pulse_baselines.items() if values
    }

    recent_resistance_faults = read_recent_faults(
        since_ts=time.time() - 86400, category="possible_mechanical_resistance", limit=20
    )

    return _ok({
        "seedling_energy_trend": trend,
        "pulse_power_baselines": pulse_summary,
        "possible_mechanical_resistance_faults_24h": len(recent_resistance_faults),
        "energy_per_metre_wh": None,
        "energy_per_metre_unavailable_reason": (
            "platform_get_gps is currently STUBBED (the real RTK unit is "
            "disconnected, see PL3.7.py's _GNSSDisabled) - there is no live "
            "distance data to divide Wh by yet. Will become available once "
            "GPS is live and wired into the motion log."
        ),
    })


def robot_get_fault_history(args, **kw):
    since_s = args.get("since_hours")
    since_ts = (time.time() - float(since_s) * 3600) if since_s is not None else None
    category = args.get("category")
    limit = int(args.get("limit", 50))
    return _ok({"faults": read_recent_faults(since_ts=since_ts, category=category, limit=limit)})
