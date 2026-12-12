# battery_monitor.py
#
# Standalone background service - polls the LiTime BLE battery
# continuously and logs every reading, independent of Hermes/any LLM call
# ("No AI calls are needed for measurement or logging" - the data exists
# whether or not anything is asking). Run this as its own long-lived
# process on the Pi (systemd unit, or `python battery_monitor.py &`) -
# it is NOT imported by PL3.7.py: BLE polling has nothing to do with the
# Arduino/Teensy serial subsystems that file already manages, and mixing
# another asyncio event loop into its Tkinter mainloop + RealSense +
# obstacle-avoidance code would be an unnecessary complication for a
# subsystem nothing else needs synchronously.
#
# hermes_plugin/robot_power's tools are pure readers of battery_state.json
# written here - they never touch Bluetooth themselves. litime-ble's BLE
# connection is exclusive (one central at a time), so a second concurrent
# connection attempt from a tool call would just fight this process for it.
#
# Uses pip package `litime-ble` (MIT, konnexio-inc) -
# https://github.com/konnexio-inc/litime-ble - a reverse-engineered
# protocol, not an official LiTime SDK; it reports NO cycle count and NO
# timestamp of its own for a reading, both added here. NOT yet validated
# against the real battery hardware - thresholds and the pack's nominal
# voltage below are best-effort defaults, not bench-confirmed.

import asyncio
import json
import os
import time
from datetime import date
from statistics import median

from litime_ble import BatteryClient

from fault_log import log_fault

BATTERY_MAC = os.environ.get("BATTERY_MAC")
if not BATTERY_MAC:
    raise RuntimeError(
        "BATTERY_MAC not set - export the LiTime battery's BLE MAC address "
        "(e.g. C8:47:80:15:5C:0F) as an environment variable before "
        "starting this. Run litime-ble's own discovery "
        "(find_litime_batteries_sync()) once to find it."
    )

POLL_INTERVAL_S = 3.0      # matches litime-ble's own BatteryClient.stream() default
RETRY_BACKOFF_S = 5.0      # pause between reconnect attempts after a dropped connection
SAMPLE_BUFFER_S = 300.0    # how long recent (ts, power_w) samples are kept for pulse correlation

# NOT bench-confirmed - LiTime sells multiple pack voltages (12V/24V/36V/
# 48V), and this project doesn't record which one is installed. These are
# deliberately RELATIVE to the first successfully observed voltage
# ("nominal_voltage_v", persisted once and never recomputed) rather than
# an absolute number, so they degrade to roughly-sane behavior regardless
# of pack size - but confirm against the real pack before trusting them
# for anything safety-critical. Temperature bounds are absolute since
# LiFePO4 chemistry's safe range doesn't depend on pack voltage.
LOW_VOLTAGE_FRACTION = float(os.environ.get("BATTERY_LOW_VOLTAGE_FRACTION", "0.75"))
HIGH_TEMP_C = float(os.environ.get("BATTERY_HIGH_TEMP_C", "60.0"))

# Mechanical-resistance correlation: a motion pulse's average power draw
# compared against the rolling median of same-type/same-direction pulses.
# KNOWN LIMITATION: with a 3s poll interval and pulses capped at 2s
# (BRIDGE_MAX_PULSE_S in PL3.7.py), many individual pulses will have ZERO
# battery samples land inside their window - this correlation is
# best-effort and sparse, not a sample for every pulse. Shortening
# POLL_INTERVAL_S would help but costs more BLE traffic; not changed here
# without a real need measured on hardware.
PULSE_WINDOW_PAD_S = 1.0
PULSE_BASELINE_MAX_SAMPLES = 20
PULSE_BASELINE_MIN_SAMPLES = 5
PULSE_ANOMALY_MULTIPLIER = 1.5

_DIR = os.path.dirname(os.path.abspath(__file__))
STATE_FILE = os.path.join(_DIR, "battery_state.json")
LOG_FILE = os.path.join(_DIR, "battery_log.jsonl")
MOTION_LOG_FILE = os.path.join(_DIR, "motion_log.jsonl")
MISSION_RESET_MARKER = os.path.join(_DIR, "mission_energy_reset_request.json")
SEEDLING_ENERGY_LOG_FILE = os.path.join(_DIR, "seedling_energy_log.jsonl")


def _load_state():
    try:
        with open(STATE_FILE) as f:
            return json.load(f)
    except Exception:
        return {}


def _save_state_atomic(state):
    # Atomic so a reader (robot_power's tools) never sees a half-written
    # file - same concern as hand_eye_calibration.py's own atomic writes,
    # just via the simpler os.replace() here since this isn't
    # safety-critical calibration data.
    tmp_path = STATE_FILE + ".tmp"
    with open(tmp_path, "w") as f:
        json.dump(state, f, indent=2)
    os.replace(tmp_path, STATE_FILE)


def _log_reading(record):
    with open(LOG_FILE, "a") as f:
        f.write(json.dumps(record) + "\n")


def _roll_energy(state, power_w, dt_hours):
    """Two independent Wh counters: a calendar-day one (resets at local
    midnight) and a mission one (reset externally via MISSION_RESET_MARKER,
    see _maybe_reset_mission_energy). Only counts actual discharge as
    "consumed" - charging shouldn't count against either counter.
    litime-ble's sign convention (per models.py): current_a positive =
    charging, negative = discharging; power_w = voltage_v * current_a, so
    power_w is NEGATIVE while discharging, not positive."""
    today = date.today().isoformat()
    if state.get("today_date") != today:
        state["today_date"] = today
        state["today_wh_consumed"] = 0.0
    if power_w < 0:
        wh = abs(power_w) * dt_hours
        state["today_wh_consumed"] = state.get("today_wh_consumed", 0.0) + wh
        state["mission_wh_consumed"] = state.get("mission_wh_consumed", 0.0) + wh
    return state


def _maybe_reset_mission_energy(state):
    """PL3.7.py's mission_start handler writes {"ts": time.time()} to
    MISSION_RESET_MARKER every time a mission actually begins running.
    This process has no other channel to that one (separate OS process) -
    a shared marker file is the same loosely-coupled pattern
    mission.json/progress.json already use elsewhere in this project."""
    try:
        with open(MISSION_RESET_MARKER) as f:
            marker_ts = json.load(f).get("ts")
    except Exception:
        return state
    if marker_ts and marker_ts != state.get("mission_energy_reset_ts"):
        state["mission_energy_reset_ts"] = marker_ts
        state["mission_wh_consumed"] = 0.0
    return state


def _maybe_log_seedling_energy(state):
    """PL3.7.py's mission_complete_task handler (outcome == "done") writes
    the completed task's id + timestamp to this same marker-file pattern
    via a small per-event file - see _SEEDLING_MARKER below. Each time a
    NEW one shows up, record the mission Wh delta since the previous
    seedling as that seedling's energy cost."""
    marker_path = os.path.join(_DIR, "seedling_planted_request.json")
    try:
        with open(marker_path) as f:
            marker = json.load(f)
    except Exception:
        return state
    marker_ts = marker.get("ts")
    if not marker_ts or marker_ts == state.get("last_seedling_marker_ts"):
        return state

    prior_wh = state.get("mission_wh_consumed_at_last_seedling", 0.0)
    current_wh = state.get("mission_wh_consumed", 0.0)
    wh_for_this_seedling = max(current_wh - prior_wh, 0.0)

    with open(SEEDLING_ENERGY_LOG_FILE, "a") as f:
        f.write(json.dumps({
            "ts": marker_ts,
            "task_id": marker.get("task_id"),
            "wh_consumed": wh_for_this_seedling,
        }) + "\n")

    state["last_seedling_marker_ts"] = marker_ts
    state["mission_wh_consumed_at_last_seedling"] = current_wh
    return state


def _check_electrical_faults(state, status):
    nominal = state.get("nominal_voltage_v")
    if nominal is None:
        state["nominal_voltage_v"] = status.voltage_v
        nominal = status.voltage_v
    elif status.voltage_v < nominal * LOW_VOLTAGE_FRACTION:
        log_fault("battery_electrical", "voltage below low-voltage fraction of nominal",
                   voltage_v=status.voltage_v, nominal_voltage_v=nominal)

    for label, temp_c in (("cell", status.cell_temp_c), ("bms", status.bms_temp_c)):
        if temp_c is not None and temp_c > HIGH_TEMP_C:
            log_fault("battery_electrical", f"{label} temperature above {HIGH_TEMP_C}C",
                       temp_c=temp_c, sensor=label)
    return state


_recent_samples = []  # [(ts, power_w), ...], pruned to SAMPLE_BUFFER_S


def _record_sample(ts, power_w):
    _recent_samples.append((ts, power_w))
    cutoff = ts - SAMPLE_BUFFER_S
    while _recent_samples and _recent_samples[0][0] < cutoff:
        _recent_samples.pop(0)


def _check_pulse_correlation(state):
    """Best-effort: look at motion_log.jsonl for pulses that have ended
    and haven't been processed yet, average whatever battery samples fall
    near their window, and compare against a rolling per-(type,direction)
    baseline. See this file's header KNOWN LIMITATION - many pulses will
    have no samples at all given the poll interval vs pulse duration."""
    if not os.path.isfile(MOTION_LOG_FILE):
        return state

    last_processed_ts = state.get("last_motion_pulse_processed_ts", 0.0)
    baselines = state.get("pulse_baselines", {})
    newest_processed = last_processed_ts

    with open(MOTION_LOG_FILE) as f:
        for line in f:
            line = line.strip()
            if not line:
                continue
            try:
                pulse = json.loads(line)
            except json.JSONDecodeError:
                continue
            ts_end = pulse.get("ts_end")
            if ts_end is None or ts_end <= last_processed_ts or ts_end > time.time():
                continue  # already processed, or still in flight

            ts_start = pulse.get("ts_start", ts_end)
            window = [
                p for (ts, p) in _recent_samples
                if ts_start - PULSE_WINDOW_PAD_S <= ts <= ts_end + PULSE_WINDOW_PAD_S
            ]
            newest_processed = max(newest_processed, ts_end)
            if not window:
                continue  # no samples landed in this pulse's window - nothing to correlate

            # abs() because power_w is negative while discharging (see
            # _roll_energy's comment on litime-ble's sign convention) -
            # "drew more power" means a bigger MAGNITUDE, and comparing
            # signed values directly would make baseline_power negative,
            # so "avg_power > baseline_power * 1.5" would almost never
            # fire (a more negative number is a SMALLER power draw, not larger).
            avg_power = abs(sum(window) / len(window))
            key = f"{pulse.get('type')}:{pulse.get('direction')}"
            history = baselines.get(key, [])

            if len(history) >= PULSE_BASELINE_MIN_SAMPLES:
                baseline_power = median(history)
                if baseline_power > 0 and avg_power > baseline_power * PULSE_ANOMALY_MULTIPLIER:
                    log_fault(
                        "possible_mechanical_resistance",
                        f"{key} pulse drew {avg_power:.1f}W, baseline median {baseline_power:.1f}W",
                        pulse_type=pulse.get("type"), direction=pulse.get("direction"),
                        avg_power_w=avg_power, baseline_power_w=baseline_power,
                    )

            history.append(avg_power)
            baselines[key] = history[-PULSE_BASELINE_MAX_SAMPLES:]

    state["pulse_baselines"] = baselines
    state["last_motion_pulse_processed_ts"] = newest_processed
    return state


async def main():
    client = BatteryClient(address=BATTERY_MAC)
    state = _load_state()
    last_ts = state.get("last_reading_ts")

    while True:
        try:
            # litime_ble's stream() does NOT connect for you - it's just a
            # thin loop over read_once_async(), which raises
            # BatteryConnectionError if self._client isn't already
            # connected. session() is the thing that actually calls
            # connect()/disconnect() (see client.py) - without it every
            # read_once_async() call fails immediately and this whole loop
            # just retries the same "Not connected" error forever.
            async with client.session():
                async for status in client.stream(interval_s=POLL_INTERVAL_S):
                    now = time.time()
                    dt_hours = ((now - last_ts) / 3600.0) if last_ts else 0.0
                    last_ts = now

                    _record_sample(now, status.power_w)
                    state = _maybe_reset_mission_energy(state)
                    state = _roll_energy(state, status.power_w, dt_hours)
                    state = _maybe_log_seedling_energy(state)
                    state = _check_electrical_faults(state, status)
                    state = _check_pulse_correlation(state)

                    charge_state = getattr(status.charge_state, "value", str(status.charge_state))
                    state.update({
                        "last_reading_ts": now,
                        "voltage_v": status.voltage_v,
                        "current_a": status.current_a,
                        "power_w": status.power_w,
                        "soc_percent": status.soc_percent,
                        "remaining_ah": status.remaining_ah,
                        "capacity_ah": status.capacity_ah,
                        "cell_temp_c": status.cell_temp_c,
                        "bms_temp_c": status.bms_temp_c,
                        "charge_state": charge_state,
                    })
                    _save_state_atomic(state)
                    _log_reading({"ts": now, **status.to_dict()})
        except Exception as e:
            log_fault("battery_comms", f"connection lost/error: {e}")
            print(f"[battery_monitor] {e} - retrying in {RETRY_BACKOFF_S}s")
            await asyncio.sleep(RETRY_BACKOFF_S)


if __name__ == "__main__":
    asyncio.run(main())
