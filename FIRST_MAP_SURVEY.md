# First operational map: reviewed movement while recording

The normal Phase 4 controller requires a verified occupancy map. That is
correct for ordinary navigation but can deadlock the first survey. The
first-map pilot is a separate **disabled-by-default** mode: recording starts
normally, then the Pi chooses short, bounded forward/turn pulses using fresh
native depth-sweep coverage. The growing, unverified occupancy grid is
advisory for selecting an unexplored heading and vetoing known obstacles;
it never authorizes motion or changes the verification flag.

There is no reverse, unattended activation, auto return-home, automatic
recovery, global coverage guarantee, or transition into live localization.
The map is saved as partial on normal bounded completion, and must be
independently validated before normal navigation. A fault stops the platform
and leaves the mapping session for inspection (the worker may independently
discard the candidate on lost tracking). All tests use mock or synthetic data.

## Hardware commissioning (do not skip)

Follow [native mapping](mapping/NATIVE.md) and
[Phase 4 commissioning](README_PHASE4.md#commissioning-and-authorization)
with power isolated during software/baseline tests. Before any powered trial,
independently verify the e-stop and electrical/firmware watchdog, actual
speed, turning rate, stopping and coast distance, battery, geofence, camera
geometry, floor tolerance, and arm/carriage park. Disable/physically isolate
the auger. Remove people from the supervised test area. Use only independently
validated drive and stop procedures for commissioning.

The current single forward wrist D435 may **not** observe the full required
sweep even for forward movement, and generally cannot clear in-place turns.
At a 70 cm optical-center height, the near floor and overhead volume can be
outside its view. A good sector reading is not full-body clearance. The
existing full-depth sweep stays mandatory; resolve coverage physically
(add appropriate sensors or revise and revalidate the mounting/sensing)
rather than loosening the software veto. Unknown depth never clears motion.
Do not mark approximate geometry verified or use the desired 10 cm accuracy
as a measured bound.

New fields in the private local autonomy_envelope.json (copy only fields,
not the entire example over your saved park values):

| Field | Meaning |
| --- | --- |
| allow_first_map_survey | Explicit opt-in, false by default |
| first_map_clearance_m | Reviewed optical depth-sector threshold (1–6 m, not distance from the bumper) |
| first_map_settle_s | Independently measured time needed to settle after a stop (0.25–5 s) |
| first_map_max_steps | Maximum short pulses (1–500), default 100 |
| first_map_max_rotation_deg | Maximum cumulative rotation (0–720°, exclusive zero), default 360 |

The existing reviewed envelope must have the measured drive/turn rate,
stopping margin, pose age, park axes, precision mode, map ID/source,
geofence, battery floor, time/distance limits, reviewer and UTC expiration.
The envelope's verified flag refers to that physical commissioning, not to
the incomplete map. Keep allow_live_dispatch false. The native localization
file must have verified=false and separately measured sweep.verified=true.
The navigation config supplies measured footprint radius and a conservative
pose-error bound but need not be a verified navigation map. Use an unused
map ID. The 1 m avoidance target is a body-boundary requirement: account for
camera setback and validated stopping/latency distance when establishing the
sector threshold; do not simply use the target as a camera distance.

## Stationary software tests

From the same project checkout on Pi:

```bash
python3 -m unittest -v test_first_map test_goto_controller
```

The new tests use real ticket admission and native guard functions, a
simulated motion window and fake mapping/arm interfaces. They do not
start PL or touch hardware. Continue using the full existing regression
suite with ARrobots installed. No C++ rebuild is needed by this change.

## Operation after independent commissioning

Use the same project/runtime environment for all processes. During initial
diagnostics leave both motion switches unset. Only after independent physical
commissioning, the local operator may select the separately reviewed first-map
mode on PL (not normal Phase 4). Never enable both switches simultaneously.
Neither the mapping tool nor the model can enable these switches.

```bash
export ROVER_PROJECT_DIR=/home/pi/Desktop/PL
export ROVER_RUNTIME_DIR="$ROVER_PROJECT_DIR/.robot_runtime"
export ROVER_RTAB_RGBD=1
unset ROVER_PHASE4_LIVE
# ROVER_FIRST_MAP_LIVE stays unset until local physical sign-off.
```

On a commissioned system, start PL with the explicit ROVER_FIRST_MAP_LIVE=1
setting and keep legacy arm programs and auxiliary/metric commands blocked.
The motor watchdog still stops on a lost 300 ms ticket. The controller uses
a 120 ms nominal pulse followed by a requested stop and the measured settling
interval. Actual motor-response timing is logged and must be validated, not
inferred from this software timing. If the tracks cannot respond to those
short pulses, stop and review the measured acceleration and timing;
never raise the watchdog to hide a motion fault.

1. With the robot physically stopped and the arm parked, acquire the
   control lease. Use robot_mapping_create with the configured name,
   park_confirmed=true and mapping_confirmed=true. Wait for fresh tracking.
2. Call robot_first_map_readiness. Treat blockers as stop conditions. This
   is diagnostic only. Check the full F/L/R sweep values.
3. Call robot_plan_first_map({}). This reads the actual parked axes and
   stopped PL, verifies commissioning, binds the session, lease and config
   digests and returns a plan ID and digest. No motor activity.
4. Review the exact plan on the Pi operator console (not through Hermes):
   ```bash
   cd /home/pi/Desktop/PL
   .venv/bin/python -m mapping.first_map PLAN_ID PLAN_SHA256
   ```
   Type AUTHORIZE FIRST MAP only after inspecting the physical area and
   exact limits. The grant is single-use and expires with the preview.
   The local runtime records are cooperative permissions, not a sandbox
   against a user or process with the same file permissions.
5. Call robot_execute_first_map with plan_id, operator_confirmed=true,
   and the same control_token. The local loop, not the model, chooses later
   observations; it stops and checks fresh tracking/depth after each pulse.
   All movement is bounded by the original map and camera session,
   geofence, pose tolerance, battery, lease, verified direction sweep and
   time/distance/rotation/step limits. The Pi checks current park before
   each pulse; the physical arm must remain secured.
6. Poll robot_get_first_map_progress with run_id. Each record includes
   before/after estimated pose, odometry and pulse elapsed time. These
   estimates are not independent reference measurements for calibration.
   To abort use robot_cancel_first_map or an independent physical stop.
   No automatic retry or resume.
7. A normal survey ending requests stop, closes the recording and waits
   for committed=true. The result is saved_partial, not verified. Use
   robot_mapping_status to inspect it, inspect the closed database, then
   restart in normal localization mode **without enabling live navigation**.
   A blocked or faulted survey must be inspected and separately reviewed.
   No automatic saving on fault and no automatic return to the origin.

The mapping/first_map controller is intentionally a bounded local
exploration pilot, not a full frontier route planner on an unknown map.
Exceeding a limit or being unable to see a safe new direction ends the run;
areas beyond camera coverage may require separate supervised surveys.
