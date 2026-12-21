# Pi 5 shared D435 mapping and supervised exploration

This branch adds an opt-in, headless C++ RTAB-Map worker. PL is the sole RealSense owner. No ROS, GPU, IMU, remote inference or second camera pipeline is used. The Pi handles both obstacle checks and tracking. Use the existing [desktop guide](README.md) separately to inspect a closed database.

**Commissioning status** — The camera protocol, geometry and task logic have simulated tests. The worker still needs compilation against the Pi installation and physical validation. No pump, arm, actuator or drive should be powered for the bench procedure. Keep ROVER_PHASE4_LIVE unset. A single forward-facing camera will typically refuse turns due to unseen coverage. This is not a safety-rated controller.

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

1. Back up the existing configuration. Use [localization.native.example.json](localization.native.example.json) as a template for the project's localization_config.json. Keep both verification fields false. Missing measurements block startup. Do not substitute nominal dimensions or a guessed pose.
2. Enter the complete left D435 serial and the fixed parked transform. R_body_camera rotates optical vectors (right, down, forward) into base axes (forward, left, up). t_body_camera_m is the optical center in metres relative to the base turning center at ground level. Include the J6 and carriage offsets. The transform goes into the RTAB-Map camera model exactly once. Use a measured upper bound on horizontal localization error for position_error_m. A changed wrist position invalidates the calibration.
3. Enter positive distances to the outermost front, rear and lateral edges from that center, maximum height including attachments, permitted floor residual and measured stopping margin. The latter must cover sensing age, processing time, actual track braking and coast with the intended load. Verify the circular footprint in navigation_config.json encloses the full parked rectangle. Test on a measured level surface.
4. Use a unique map_id for every new frame. It must match the database filename without .db. Never reuse a name after changing the coordinate origin. Check a desktop database's coordinate axes, scale, camera mount and orientation independently before considering it for navigation. Relocalization requires recent accepted visual matches. Ambiguous aisles can still produce wrong matches.
5. Close the RTAB-Map GUI, RealSense Viewer and any existing PL instance before starting the new PL. Keep the arm mechanically stationary. PL opens camera and serial devices. The following example assumes a configured, isolated bench, desktop session and the original project directory on the Pi.

```bash
cd /home/pi/Desktop/PL
export ROVER_PROJECT_DIR="$PWD"
export ROVER_RUNTIME_DIR="$PWD/.robot_runtime"
export ROVER_RTAB_RGBD=1
unset ROVER_PHASE4_LIVE ROVER_GNSS_VO ROVER_RTAB_FEED
.venv/bin/python PL3.7.py
```

In another terminal in the same checkout, use the same runtime paths. Choose **one** command for a session. The example assumes map_id is warehouse. The optional ROVER_MAPPING_RUNTIME must match across all processes. It defaults to a private per-user directory on /dev/shm. The supervisor owns capture.enabled. Do not manually create the marker.

```bash
export ROVER_PROJECT_DIR="$PWD"
export ROVER_RUNTIME_DIR="$PWD/.robot_runtime"
mkdir -p "$ROVER_RUNTIME_DIR/rtabmap"
.venv/bin/python -m mapping.live new "$ROVER_RUNTIME_DIR/rtabmap/warehouse.db" --park-confirmed
```

Stop with Ctrl+C and wait for the database to close. New mode refuses an existing file. To localize, provide a populated, closed RTAB-Map database. The supervisor uses an SQLite backup in a private temporary directory. Allow space for a full copy. If the source lacks occupancy grids, the worker attempts to rebuild them from saved depth keyframes. Maps missing both inputs cannot provide navigation data.

```bash
.venv/bin/python -m mapping.live localize "$ROVER_RUNTIME_DIR/rtabmap/warehouse.db" --park-confirmed
```

Use a third terminal to inspect the latest report while running.

```bash
python3 -m json.tool .robot_runtime/mapping_status.json
python3 -m json.tool .robot_runtime/depth_sweep.json
```

## What runs during capture

- PL requests 640 × 480 at 30 Hz, left Y8 infrared and Z16 depth with the emitter off. This is a request to the camera. Measure delivered tracking rate on the Pi. The legacy ROVER_RTAB_FEED mode still serves PLSCAN1 and PLIR1 when native mode is off.
- The bounded writer drops frames under load. It requires registered, rectified depth and IR with matching camera clock domains and at most 5 ms skew. One atomic rgbd.bin carries camera identity, calibration, depth scale and both images. Acquisition time is host receipt time. Reconfiguring for color changes the camera session and invalidates the native run.
- The C++ worker runs visual odometry on incoming pairs and attempts map updates at most every 400 ms. It crops the optimized occupancy grid to at most 256 × 256. The Python supervisor writes local_map.json and localization.json with the same source timestamp, sequence, map and session identifiers. Readers reject mixed pairs. The original grid and last match timestamps remain separate. Unknown cells stay blocked.
- Base pose uses the map correction. Distance and cumulative absolute yaw use differences of continuous odometry. They are estimates and will include drift and stationary noise. A jump, missing tracking, mismatched camera or stale sample ends the session and invalidates outputs. Restart explicitly and review a new plan.
- Live depth checks use all pixels for obstacle and negative-height evidence. A 5 cm sampling grid checks floor support and visibility in front of the body and around a conservative turn envelope. Missing support or blind zones yield unknown. Thin hazards, glass and drop-offs can still be missed. Never interpret a missing return as open space. Verify independent stop hardware and add appropriate sensing where a maneuver lacks coverage.
- PL retains its sector veto and motion expiry. Native mode also blocks legacy directional drive commands, rechecks the requested sweep at ticket consumption and monitors the active ticket. A mapping or camera failure cannot be cleared by reusing an old ticket. Mapping is never itself a movement grant.

## Hermes tools

Load the updated rover_control plugin on the Pi with the same project and runtime. A Samsung Hermes instance needs an existing trusted transport to that Pi executor. This change does not install anything on the Samsung.

| Tool | Operation |
| --- | --- |
| robot_mapping_status | Return pose, odometry distance, age, session ID and current sweep diagnostics. Unverified tracking remains diagnostic. |
| robot_mapping_start | Request a new map by name with park_confirmed true. The stationary PL bridge must report MANUAL, stopped and native RGB-D. |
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
