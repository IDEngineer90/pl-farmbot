# robot_power

Hermes plugin for battery/power/health data. Every tool here is a pure
reader of files written by two things that are **not** Hermes plugins
and run independently of any AI call:

- `battery_monitor.py` (project root) - polls a LiTime BLE battery
  continuously via the `litime-ble` pip package and logs every
  reading, 24/7, whether or not anything is asking. Runs EMBEDDED
  inside `PL3.7.py`'s own process, on its own daemon thread with its
  own asyncio event loop (started automatically whenever PL3.7 starts -
  see PL3.7.py's "BATTERY MONITORING" section) - not a separate
  subprocess or systemd unit, so there's no second Python environment
  or venv path to manage. Its own `if __name__ == "__main__":` block
  still works for standalone/bench use too.
- `PL3.7.py` - writes a few small cross-process marker files (mission
  start, seedling-planted events) and logs its own platform comms
  errors into the shared fault log.

No tool in this plugin touches Bluetooth or any hardware. litime-ble's
BLE connection is exclusive (one central device at a time), so a tool
call opening a second connection would just fight battery_monitor's
thread for it - this plugin never does that.

## Running the background monitor

Starting PL3.7.py is enough - no separate command needed. The battery's
MAC address (`C8:47:80:46:BC:ED`, this robot's actual LiTime 51.2V
100Ah pack) is a real default in `battery_monitor.py`, not a required
env var; override it only for a bench test against a different pack:

```
export BATTERY_MAC="C8:47:80:15:5C:0F"   # optional override
python PL3.7.py
```

If `litime_ble` isn't installed, or anything else about importing
`battery_monitor` fails, PL3.7 logs it and keeps running without
battery monitoring - a missing/broken BLE dependency never takes down
the rover's actual movement/camera/mission systems.

NOT yet validated against real hardware - see `battery_monitor.py`'s own
header for which thresholds/assumptions are best-effort defaults, not
bench-confirmed.

## On-disk files

| File | Written by | Read by |
|---|---|---|
| `battery_state.json` | battery_monitor.py | robot_power's tools |
| `battery_log.jsonl` | battery_monitor.py | (not read by any tool yet - raw history) |
| `motion_log.jsonl` | PL3.7.py (every drive/third_motor pulse) | battery_monitor.py |
| `seedling_energy_log.jsonl` | battery_monitor.py | robot_power's tools |
| `fault_log.jsonl` | battery_monitor.py, PL3.7.py, rover_control | robot_get_fault_history |
| `mission_energy_reset_request.json` | PL3.7.py (on mission_start) | battery_monitor.py |
| `seedling_planted_request.json` | PL3.7.py (on a "seedling"-named task completing) | battery_monitor.py |

All gitignored - runtime-generated data, same category as `captures/`,
`history/`, `calibration/`.

## Tools

- **`robot_get_battery_status`** - last known voltage/current/power/SOC%/
  temps/charge_state + `reading_age_s` + `stale`. `stale=true` means
  treat this as missing data, not a current reading - that's the whole
  point of carrying an explicit age instead of just the last values.
- **`robot_get_energy_usage(scope)`** - Wh consumed `"today"` (resets at
  local midnight), `"mission"` (resets on `mission_start`), or
  `"per_seedling"` (average + recent individual readings).
- **`robot_estimate_runtime`** - minutes remaining before the battery
  hits its return reserve (a fixed SOC% - see below), from the
  *instantaneous* discharge current, not an average. Returns
  `notice_to_user` when the reserve is reached or crossed - the calling
  agent should relay that to the human, not just act on it silently.
- **`robot_get_power_status`** - the above three combined into one
  dashboard call.
- **`robot_get_motion_health`** - Wh-per-seedling trend (is it rising?),
  rolling median power draw per pulse type/direction, and a 24h count of
  inferred mechanical-resistance faults. `energy_per_metre_wh` is always
  `null` right now - `platform_get_gps` is stubbed (no live RTK), so
  there's no distance to divide Wh by yet.
- **`robot_get_fault_history`** - logged anomalies, newest first:
  `battery_electrical`, `battery_comms`, `platform_comms`, `arm_comms`,
  `possible_mechanical_resistance`.

## Return-reserve policy

Fixed state-of-charge percentage (`BATTERY_RESERVE_SOC_PERCENT` env var,
default 20%) - chosen over a Wh-based or GPS-distance-based reserve
specifically because GPS isn't live yet and a distance-based reserve
would be unusable until it is.

## "Seedling" detection - a heuristic, not a real mission-schema field

`mission.json` tasks are only typed `"goto"`/`"action"` today - nothing
marks "this one plants a seedling". Rather than guess that every
completed `"action"` task is a seedling (wrong for e.g. a homing or
calibration action), `PL3.7.py`'s `_log_event()` only fires the
seedling-energy marker when the completed task's id/name contains the
word "seedling" (case-insensitive) - true for a `mission.json` task id
like `"seedling_3"`, and equally true for a direct
`robot_log_event(task="seedling_planted", ...)` call. Name tasks
accordingly if you want them counted.

## Known limitations

- **Mechanical-resistance correlation is sparse.** `battery_monitor.py`
  polls every 3s; drive/third_motor pulses are capped at 2s
  (`BRIDGE_MAX_PULSE_S` in `PL3.7.py`). Many individual pulses will have
  zero battery samples land inside their window and simply aren't
  correlated - this is best-effort, not a sample for every pulse.
- **Electrical fault thresholds are relative, not bench-confirmed.**
  LiTime sells multiple pack voltages; this project doesn't record which
  one is installed, so the low-voltage check is a fraction of whatever
  voltage was first observed (`nominal_voltage_v`), not an absolute
  number tied to a specific pack. Confirm against the real battery
  before trusting it for anything safety-critical.
- **litime-ble's protocol is reverse-engineered** (not an official
  LiTime SDK) and reports no cycle count and no reading timestamp of its
  own - both added here.
