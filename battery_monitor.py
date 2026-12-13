# battery_monitor.py
#
# Polls the LiTime BLE battery continuously and logs every reading,
# independent of Hermes/any LLM call ("No AI calls are needed for
# measurement or logging" - the data exists whether or not anything is
# asking).
#
# Normally runs EMBEDDED inside PL3.7.py's own process, on its own
# daemon thread with its own asyncio event loop (see PL3.7.py's
# "BATTERY MONITORING" section) - same architecture as that file's
# realsense_thread()/autonomous_loop() threads, just running an asyncio
# coroutine (main() below) instead of a plain sync loop. This keeps
# everything in one Python environment/process (no venv path to
# hardcode, no separate subprocess/systemd unit, starts automatically
# whenever PL3.7 does) while staying logically independent: nothing in
# PL3.7.py's own Tkinter/RealSense/serial code calls into this module
# except to start main() on its own thread and set a stop event on
# close.
#
# main()'s own `if __name__ == "__main__":` block below still works
# standalone too (`python battery_monitor.py`) for manual testing/
# bench debugging without starting all of PL3.7.
#
# hermes_plugin/robot_power's tools are pure readers of battery_state.json
# written here - they never touch Bluetooth themselves. litime-ble's BLE
# connection is exclusive (one central at a time), so a second concurrent
# connection attempt from a tool call would just fight this thread for it.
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

# This robot's actual battery (LiTime 51.2V 100Ah, BLE name
# "L-51100GBN250-B01751") - a real default rather than a required env
# var, so PL3.7.py's own import of this module can't fail just because
# the var wasn't exported. BATTERY_MAC still overrides it, e.g. for a
# bench test against a different pack.
BATTERY_MAC = os.environ.get("BATTERY_MAC") or "C8:47:80:46:BC:ED"

POLL_INTERVAL_S = 3.0      # matches litime-ble's own BatteryClient.stream() default
RETRY_BACKOFF_S = 5.0      # pause between reconnect attempts after a dropped connection
SAMPLE_BUFFER_S = 300.0    # how long recent (ts, power_w) samples are kept for pulse correlation

# If a gap this long or longer passes between two successful readings
# (BLE dropped, retried, eventually reconnected), do NOT integrate that
# whole gap as energy at the single power reading either side of it -
# that single instantaneous reading is a poor stand-in for however much
# the draw actually varied during a real outage, and would otherwise
# silently over- or under-count Wh. Default is comfortably above one
# normal retry cycle (RETRY_BACKOFF_S plus however long reconnecting
# itself takes) so a single transient drop isn't treated as a gap.
MAX_GAP_FOR_ENERGY_S = float(os.environ.get("BATTERY_MAX_GAP_FOR_ENERGY_S", "15.0"))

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


async def main(stop_event=None):
    """
    stop_event: an optional threading.Event (set from the thread that
    started this coroutine, e.g. PL3.7.py's on_close()) - checked
    between readings and after a dropped-connection backoff so this
    returns (letting session()'s own `finally` disconnect cleanly)
    instead of retrying forever. Standalone use (`python
    battery_monitor.py`) passes None and just runs until killed, same
    as before.
    """
    def _stop_requested():
        return stop_event is not None and stop_event.is_set()

    client = BatteryClient(address=BATTERY_MAC)
    state = _load_state()
    last_ts = state.get("last_reading_ts")

    while not _stop_requested():
        try:
            # litime_ble's stream() does NOT connect for you - it's just a
            # thin loop over read_once_async(), which raises
            # BatteryConnectionError if self._client isn't already
            # connected. session() is the thing that actually calls
            # connect()/disconnect() (see client.py) - without it every
            # read_once_async() call fails immediately and this whole loop
            # just retries the same "Not connected" error forever.
            async with client.session():
                print(f"[battery_monitor] connected to {BATTERY_MAC}")
                async for status in client.stream(interval_s=POLL_INTERVAL_S):
                    now = time.time()
                    gap_s = (now - last_ts) if last_ts else None
                    if gap_s is not None and gap_s >= MAX_GAP_FOR_ENERGY_S:
                        # A comms drop/retry happened since the last reading -
                        # don't attribute that whole gap's energy to this one
                        # instantaneous reading (see MAX_GAP_FOR_ENERGY_S).
                        log_fault("battery_comms", f"resumed after a {gap_s:.0f}s gap - not counting energy for it", gap_s=gap_s)
                        dt_hours = 0.0
                    else:
                        dt_hours = (gap_s / 3600.0) if gap_s else 0.0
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

                    if _stop_requested():
                        break  # exits the async with -> session() disconnects cleanly
                print("[battery_monitor] session ended, disconnecting")
        except Exception as e:
            log_fault("battery_comms", f"connection lost/error: {e}")
            print(f"[battery_monitor] {e} - retrying in {RETRY_BACKOFF_S}s")
            # Polled in small increments (rather than one asyncio.sleep(RETRY_BACKOFF_S))
            # so a shutdown request doesn't have to wait out the whole backoff.
            backoff_deadline = time.time() + RETRY_BACKOFF_S
            while not _stop_requested() and time.time() < backoff_deadline:
                await asyncio.sleep(min(0.2, backoff_deadline - time.time()))

    print("[battery_monitor] stop requested - disconnected")


if __name__ == "__main__":
    asyncio.run(main())
