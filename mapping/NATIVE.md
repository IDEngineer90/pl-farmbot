# Pi 5 shared D435 mapping and supervised exploration

This branch adds an opt-in, headless C++ RTAB-Map worker. PL is the sole RealSense owner. No ROS, GPU, IMU, remote inference or second camera pipeline is used. The Pi handles both obstacle checks and tracking. Use the existing [desktop guide](README.md) separately to inspect a closed database.

**Commissioning status** — The camera protocol, geometry and task logic have simulated tests. The worker still needs compilation against the Pi installation and physical validation. No pump, arm, actuator or drive should be powered for the bench procedure. Keep ROVER_PHASE4_LIVE unset. A single forward-facing camera will typically refuse turns due to unseen coverage. This is not a safety-rated controller.

For moving during a first recording, see [the separate first-map survey pilot](../FIRST_MAP_SURVEY.md). It is disabled by default and does not authorize ordinary drive commands or verify an unfinished map.

## Normal operation uses localization

The native supervisor and Hermes start in **localize** mode when invoked. There is no automatic process launch on boot. No map write is implied by a navigation request, a camera restart or a failed match. This policy applies to the headless Pi worker. It does not change the desktop GUI or the separate depth-only pilot.

| Situation | Action |
| --- | --- |
| Ordinary navigation, patrol or inspection | With the platform stopped and camera confirmed parked, call `robot_mapping_start({"park_confirmed":true})`. The configured map name is used. |
| No file at the configured path | Check the filename, mounted storage and backups. If this is genuinely the first survey, explicitly request `robot_mapping_create`. |
| No reliable match, lost tracking or a damaged file | Keep motion stopped. Check landmarks, calibration, camera and database. Retry localization on a known-good map after closure. Never record over it. |
| Temporary obstruction or unknown depth | Keep the live obstacle and sweep vetoes active. Do not start recording. |
| New section or lasting layout change confirmed by the operator | Stop the current session, wait for closure, then use the separate extension procedure below. |
| First survey or extension completed | Wait for `closed=true` and `committed=true`. Inspect the result, revalidate the map and start the next session normally in localization. |

**Migration for existing agents** — Change scripts that previously used `robot_mapping_start` for first-time recording to `robot_mapping_create`. Creation and extension both require a named map, `park_confirmed=true` and `mapping_confirmed=true` for that request. Never prefill mapping confirmation for ordinary starts. Keep one version of the Pi plugin, project and worker together. Run `python3 -m unittest -v test_localization_default` for an isolated check with SQLite fixtures.

## Build without starting the robot

Use a separate checkout with your existing Python environment and the Annin v8.1 ARrobots module as in [the Phase 4 test instructions](../README_PHASE4.md). Install the C++ headers and CMake configuration from the same RTAB-Map build used on the Pi. The build expects the rtabmap::core CMake target, LocalGridMaker, LocalGridCache, global_map/OccupancyGrid and OpenCV. The GUI executable alone is insufficient.

```bash
bash mapping/check_native.sh
```

If CMake cannot find the package, locate RTABMapConfig.cmake in the installed prefix or RTAB-Map build folder. Pass its directory as RTABMap_DIR when configuring. Never mix headers from a different build with the runtime libraries.

```bash
find /usr/local "$HOME/rtabmap/build" -name RTABMapConfig.cmake
cmake -S mapping -B build/mapping -DCMAKE_BUILD_TYPE=Release
cmake --build build/mapping --target pl_rgbd_worker --parallel 2
```

## Configure for a stationary bench

1. Back up the existing configuration. Use [localization.native.example.json](localization.native.example.json) as a template for the project's localization_config.json. Keep both verification fields false. Missing measurements block calibrated operational mapping and localization. For a camera-only diagnostic recording with incomplete measurements, use the separate stationary commissioning mode below. Do not substitute nominal dimensions or a guessed pose.
2. Enter the complete left D435 serial and the fixed parked transform. R_body_camera rotates optical vectors (right, down, forward) into base axes (forward, left, up). t_body_camera_m is the optical center in metres relative to the base turning center at ground level. Include the J6 and carriage offsets. The transform goes into the RTAB-Map camera model exactly once. Use a measured upper bound on horizontal localization error for position_error_m. A changed wrist position invalidates the calibration.
3. Enter positive distances to the outermost front, rear and lateral edges from that center, maximum height including attachments, permitted floor residual and measured stopping margin. The latter must cover sensing age, processing time, actual track braking and coast with the intended load. Verify the circular footprint in navigation_config.json encloses the full parked rectangle. Test on a measured level surface.
4. Use a unique map_id for every new frame. It must match the database filename without .db. Never reuse a name after changing the coordinate origin. Check a desktop database's coordinate axes, scale, camera mount and orientation independently before considering it for navigation. Relocalization requires recent accepted visual matches. Ambiguous aisles can still produce wrong matches.
5. Close the RTAB-Map GUI, RealSense Viewer and any existing PL instance before starting the new PL. Keep the arm mechanically stationary. PL opens camera and serial devices. The following example assumes a configured, isolated bench, desktop session and the original project directory on the Pi.

```bash
cd /home/pi/Desktop/PL
export ROVER_PROJECT_DIR="$PWD"
export ROVER_RUNTIME_DIR="$PWD/.robot_runtime"
export ROVER_RTAB_RGBD=1
unset ROVER_PHASE4_LIVE ROVER_FIRST_MAP_LIVE ROVER_GNSS_VO ROVER_RTAB_FEED
.venv/bin/python PL3.7.py
```

In another terminal in the same checkout, use the same runtime paths. The optional ROVER_MAPPING_RUNTIME must match across all processes. It defaults to a private per-user directory on /dev/shm. The supervisor owns capture.enabled. Do not manually create the marker.

### Stationary camera-only commissioning (before geometry calibration)

This is a separate diagnostic mode for cases where the D435 and native worker
are installed but `position_error_m`, `sweep.floor_tolerance_m` or the
camera-to-body transform are not yet measured. It does not change any
configuration or verification flag. Both localization and sweep `verified`
must remain false; specify the actual D435 serial and configured map ID.

**Before starting:** physically secure the arm and carriage in the selected
park pose, establish actual standstill, and use the hardware's approved
isolation procedure for *all* actuators (including auxiliary drives). Keep
the Pi and camera powered. Do not remove holding power from an unsupported
arm. No arm motion, platform motion, homing or mission resume during this
test. The software only checks PL's reported state; it cannot prove physical
isolation. PL must report native RGB-D, MANUAL, last command S, both live
dispatch flags false, matching camera serial, and no pending motion, metric
move, maintenance or scan hold. PL's obstacle-trip latch may already be set
from an earlier interrupted drive: this is not a live clearance measurement.
Stationary camera-only commissioning may observe it unchanged, with actuators
physically isolated. It neither resets nor acknowledges the latch, and
records its initial value. All movement guards remain unchanged. Do not
disable obstacle checks or issue a movement command to clear the latch.

After these checks and explicit local operator confirmation, either ask
Hermes to call:

```json
{"name":"warehouse","park_confirmed":true,"mapping_confirmed":true,"commissioning":true,"drives_isolated":true}
```

using `robot_mapping_create` (include the current control token if a lease
is held), or start from the local Pi console instead:

```bash
cd /home/pi/Desktop/PL
export ROVER_PROJECT_DIR="$PWD"
export ROVER_RUNTIME_DIR="$PWD/.robot_runtime"
.venv/bin/python -m mapping.live commissioning "$ROVER_RUNTIME_DIR/rtabmap/commissioning/warehouse.db" --park-confirmed --confirm-mapping --drives-isolated
```

Do not run both. Inspect `robot_mapping_status` or
`.robot_runtime/mapping_status.json` and wait for fresh camera tracking.
Stop by requesting `robot_mapping_stop` with the active native session ID
(or Ctrl+C in the local console method). Wait for `closed=true` and
`committed=true`. Check
`.robot_runtime/rtabmap/commissioning/warehouse.db` with the RTAB-Map
database viewer after closure. The target must not already exist; preserve
any existing diagnostic recording rather than overwriting it.

This worker uses standard camera-centred forward/left/up coordinates and
zero translation, **not** the approximate body transform. The diagnostic
database represents only what the stationary camera sees. It is not a
calibrated ground-aligned map; the occupancy grid is not a collision check.
A dark, featureless, or poorly synchronized scene can prevent tracking or
a usable grid; in that case the supervisor rejects the recording. The same
fresh tracking, clean shutdown and SQLite checks apply before committing.
Loss of PL communication, a changed motion epoch or obstacle latch, a scan hold,
a changed configuration or stale camera data also rejects the recording.

No operational localization, local map, or depth sweep is published (their
snapshots stay invalid). The status reports camera tracking separately
from `tracking_ok=false`, `localization_valid=false`, and
`execution_allowed=false`. The separate directory is excluded from normal
mapping tools; never copy this database into the operational map directory.
No first-map movement tickets or autonomous navigation are authorized.
After inspection, measure and independently validate the geometry and
accuracy, then follow the separate operational first-survey procedure with
its own required checks.

### Ordinary start

Use the configured map from `$ROVER_RUNTIME_DIR/rtabmap/<map_id>.db`. The saved database must be closed and populated. The native process gets a temporary SQLite copy. Allow space for the entire copy. Ordinary localization never publishes edits to the saved database.

```bash
export ROVER_PROJECT_DIR="$PWD"
export ROVER_RUNTIME_DIR="$PWD/.robot_runtime"
.venv/bin/python -m mapping.live --park-confirmed
```

The previous explicit form `python3 -m mapping.live localize PATH.db --park-confirmed` also works. The filename must match the configured map ID. Wait for a fresh positive visual match to a saved map before relying on the pose. Stop with Ctrl+C and wait for closure before switching modes.

### First survey only

Use only when an operator deliberately chooses to record a new area. The example assumes map_id is warehouse. The target must be unused. The supervisor stages the database separately and installs it only after a clean stop with recent tracking, successful worker exit and database validation. Interrupted first surveys are discarded. Do not use this as a recovery procedure for failed localization.

```bash
mkdir -p "$ROVER_RUNTIME_DIR/rtabmap"
.venv/bin/python -m mapping.live new "$ROVER_RUNTIME_DIR/rtabmap/warehouse.db" --park-confirmed --confirm-mapping
```

Use a third terminal to inspect the latest report while running.

```bash
python3 -m json.tool .robot_runtime/mapping_status.json
python3 -m json.tool .robot_runtime/depth_sweep.json
```

## What runs during capture

- PL requests 640 × 480 at 30 Hz, left Y8 infrared and Z16 depth with the emitter off. This is a request to the camera. Measure delivered tracking rate on the Pi. The legacy ROVER_RTAB_FEED mode still serves PLSCAN1 and PLIR1 when native mode is off.
- The bounded writer drops frames under load. It requires registered, rectified depth and IR with matching camera clock domains and at most 5 ms skew. One atomic rgbd.bin carries camera identity, calibration, depth scale and both images. Acquisition time is host receipt time. Reconfiguring for color changes the camera session and invalidates the native run.
- The C++ worker runs visual odometry on incoming pairs and attempts RTAB-Map processing at most every 400 ms. In localization it disables incremental memory and per-frame local grid generation. Navigation still uses the saved node grids, reconstructed from stored depth keyframes when needed. Maps missing both inputs cannot supply a usable grid. Loading and assembling a large saved map can still consume significant memory. It crops the optimized occupancy grid to at most 256 × 256. The Python supervisor writes local_map.json and localization.json with the same source timestamp, sequence, map and session identifiers. Readers reject mixed pairs. The original grid and last match timestamps remain separate. Unknown cells stay blocked.
- Base pose uses the map correction. Distance and cumulative absolute yaw use differences of continuous odometry. They are estimates and will include drift and stationary noise. A jump, missing tracking, mismatched camera or stale sample ends the session and invalidates outputs. Restart explicitly and review a new plan.
- Live depth checks use all pixels for obstacle and negative-height evidence. A 5 cm sampling grid checks floor support and visibility in front of the body and around a conservative turn envelope. Missing support or blind zones yield unknown. Thin hazards, glass and drop-offs can still be missed. Never interpret a missing return as open space. Verify independent stop hardware and add appropriate sensing where a maneuver lacks coverage.
- PL retains its sector veto and motion expiry. Native mode also blocks legacy directional drive commands, rechecks the requested sweep at ticket consumption and monitors the active ticket. A mapping or camera failure cannot be cleared by reusing an old ticket. Mapping is never itself a movement grant.

## Hermes tools

Load the updated rover_control plugin on the Pi with the same project and runtime. A Samsung Hermes instance needs an existing trusted transport to that Pi executor. This change does not install anything on the Samsung.

| Tool | Operation |
| --- | --- |
| robot_mapping_status | Read default_mode, session mode, mapping_active, tracking, pose and live sweeps. When idle or closed, check map_state and next_action. A stale session has unknown activity. Check closed before reusing a database. |
| robot_mapping_start | Localize by default with park_confirmed true. PL must report MANUAL, stopped and native RGB-D. The optional name must equal the configured map ID. |
| robot_mapping_create | Explicit first survey only. With `commissioning=true` and explicit `drives_isolated=true`, record a separate stationary camera-only database as above. |
| robot_mapping_load / robot_relocalize | Start a new localization session on a working copy. Stop the previous session first. |
| robot_mapping_stop | Request clean shutdown by native_session. Wait for closure before archiving. |
| robot_mapping_save | Copy a closed database by name to a new archive in the runtime rtabmap directory. |
| robot_localize / robot_get_local_map / robot_get_world_state | Existing verified Phase 4 interfaces. |
| robot_start_exploration | Save home, current map and limits. Continuous planning defaults on. |
| robot_find_frontiers / robot_select_exploration_target | Rank viewpoints in reachable free space, avoid repeat visits and check a return route. |
| robot_get_exploration_status / robot_get_exploration_report | Read pending leg, progress, recorded observations and recent results by exploration_id. |
| robot_pause_exploration / robot_resume_exploration / robot_cancel_exploration | Revoke pending plans, request a stop on active legs and recheck before resuming planning. |
| robot_get_map_coverage / robot_scan_surroundings | Summarize the current grid window and read existing camera sectors. No arm sweep. |
| robot_record_discovery | Save an unverified observation with optional quantity, XYZ or object GPS. The report accepts object and near_gps to rank observations by approximate distance. |
| robot_return_home / robot_estimate_return_energy | Preview home and estimate return cost using measured consumption and battery telemetry. |

For a new survey, use robot_start_exploration with the following example limits after commissioning the map and pose inputs.

```json
{"range_m":2,"max_duration_minutes":10,"max_distance_m":15,"minimum_battery_percent":25,"target_coverage_percent":90,"continuous":true}
```

Each pending.robot_plan_task contains the exact arguments to robot_plan_task, including exploration_id. Use robot_execute_task with dry_run true for inspection. A simulation cannot mark a physical waypoint visited. A completed reviewed leg triggers another selection, never another motor command. Each leg, including the home leg, needs its own local Phase 4 approval. Pause, cancellation, changed session or a new selection invalidates the old proposal. If a worker dies, inspect the robot and begin a fresh survey. There is no automatic movement recovery.

Survey files live under .robot_runtime/explorations. Coverage counts known cells in the current window only. Home must remain reachable within that window. The reserve uses [exploration_energy.example.json](../exploration_energy.example.json) copied locally as exploration_energy.json with independently measured usable capacity, conservative Wh/m, overhead and a safety factor of at least 1. It includes the outbound and return path in the estimate. Missing measurements or stale battery telemetry block live survey legs.

## Before any physical trial

Record CPU load, frame intervals, stale-frame trips, stationary drift, translation and yaw errors, loop corrections, restart accuracy and stop latency. Test IR-off-emitter depth against the previous obstacle feed, low and overhead objects, blind turns, floor gaps, missing IR, worker failure, camera changes and lost localization with drives isolated. Verify correct parked geometry, lease, watchdog, geofence and emergency stop independently. Keep live movement disabled until all hardware checks and the separate [Phase 4 commissioning procedure](../README_PHASE4.md#commissioning-and-authorization) pass.

## Continue a saved map on another day

All six tools run on the Pi. They use the same runtime rtabmap folder as robot_mapping_start. Give Hermes a filename without .db. Close the desktop GUI and other writers first. The native lock coordinates the bridge and Hermes only. Keep backups on separate storage as well. A backup on the same SD card cannot protect against card failure.

| Hermes tool | Example arguments | Result |
|---|---|---|
| robot_mapping_sessions | `{"name":"warehouse"}` | Read the closed database's session IDs, node counts, sensor timestamps and inter-session links. |
| robot_mapping_backup | `{"name":"warehouse","archive":"warehouse_day1"}` | Make a checked SQLite copy. This is an alias for robot_mapping_save. |
| robot_mapping_extend | `{"name":"warehouse","park_confirmed":true,"mapping_confirmed":true}` | Start a new live session against a private copy. Automatically keep a separate backup. |
| robot_mapping_changes | `{"name":"warehouse"}` | Compare the latest session with all prior sessions. Optional integer session_id selects an earlier comparison. |
| robot_mapping_merge | `{"name":"warehouse","incoming":"section_b","output":"warehouse_ab"}` | Reprocess a separate, overlapping scan into a new database. Both sources stay intact. |
| robot_mapping_restore | `{"archive":"warehouse_day1","name":"warehouse_recovered"}` | Recover a backup under an unused name. Choose the recovered map ID explicitly before loading it. |

Supply control_token for mutating tools when a control lease is held. Backup, restore and session listing use Python and SQLite. Extension and occupancy comparisons require the rebuilt pl_rgbd_worker. Merge requires rtabmap-reprocess with append mode (-a) on the Pi's PATH. Check with `command -v rtabmap-reprocess`. Merge and comparison are synchronous offline jobs that can take minutes. Allow space for the original, backup, working copies, new data and SQLite journals. Archives remain until the operator removes them.

### First extension test

1. Use a disposable copy of an existing survey. Keep drives isolated, PL in MANUAL at stop with native RGB-D enabled, ROVER_PHASE4_LIVE unset and localization_config.json verified set to false. Set map_id to the copy's basename. Use the original calibrated camera pose and a distinctive view from the previous session. Confirm the arm and carriage remain parked.
2. Call robot_mapping_sessions and record the initial IDs. Call robot_mapping_extend. Save its native_session token. The launch response alone does not confirm tracking. Wait for robot_mapping_status with the same token and tracking true. The worker waits for a global visual match to an original node. If the first match times out, inspect native.log and try a more distinctive viewpoint. No tool here commands motion.
3. After collecting observations, call robot_mapping_stop with that native_session. Wait for robot_mapping_status with the matching token, closed true and committed true. Retain the archive name. Verify one more session appears in robot_mapping_sessions. For a direct terminal test use the command below and press Ctrl+C once for a clean stop. Allow the worker to finish closing the database.

```bash
.venv/bin/python -m mapping.live extend "$ROVER_RUNTIME_DIR/rtabmap/warehouse.db" --park-confirmed --confirm-mapping
```

4. Run robot_mapping_changes and inspect the result in the desktop viewer with capture stopped. Check known landmarks, scale and origin, especially in similar aisles. Verify relocalization and review saved goals and object coordinates again after graph optimization. Keep verification off until commissioning is repeated.

The bridge discards the candidate if tracking fails, the camera changes, the worker exits unsuccessfully or a clean stop with recent tracking is missing. Before atomic replacement it checks SQLite integrity, original node identities, raw poses and timestamps, the number of added sessions, session connectivity and a global loop closure back to the original. It also checks that the source file has not changed. The same graph checks apply to a merge. Graph links alone cannot rule out false matches. If the process is killed before a final report, inspect the database and archive before retrying. Never manually remove SQLite journals to bypass the closed-file check.

### Reading a change report

The worker builds two occupancy grids from one optimized pose graph on a private database copy. The report gives counts, square metres and up to ten sample cell centers in map metres for newly observed area, free space that became occupied and obstacles that became free. Unobserved cells cannot establish removal. The report compares observations at grid resolution. Viewpoint, sensor noise and alignment errors can all produce apparent changes. This report cannot identify objects or authorize movement.

## Multi-view autonomous exploration

See [continuous exploration](../CONTINUOUS_EXPLORATION.md) for the separately approved multi-view mission. The original survey tools above retain per-leg approval.
