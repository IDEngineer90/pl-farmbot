# Phase 4 supervised navigation and arm planning

This branch is for simulation and supervised commissioning. The base has no wheel encoders. No physical calibration accompanies this code. New base dispatch is disabled by default. Existing manual, legacy AUTO and maintenance paths remain distinct. Keep the physical emergency stop available and supervise all tests. A software stop reply or a step-count report cannot confirm physical standstill.

## Reproduce software checks

Use the existing Pi project environment. The repository excludes Annin's ARrobots directory. Supply the official v8.1 ARrobots/ARrobot.py as described in .gitignore, on PYTHONPATH or under the project root. Use NumPy, pyserial and OpenCV for the tests. PL itself also requires the existing Pi camera, serial, battery and GUI dependencies.

```bash
export ROVER_PROJECT_DIR="$PWD"
export ROVER_RUNTIME_DIR="$PWD/.robot_runtime"
python3 -m unittest discover -v
```

Run tests on a checkout separate from a running controller. They use synthetic sensors, temporary runtime files and simulated serial devices. The OpenCV tests skip if cv2 is absent. Loading PL3.7.py directly opens devices. No new firmware is included.

The plugin adds ten tools. Restart Hermes with the updated rover_control directory and the same project, runtime and local clock as PL. Use one Pi hardware owner and one serial connection per device. See [phase 3](TASK_TOOLS.md) for unchanged contracts and [the registration manifest](hermes_plugin/rover_control/plugin.yaml) for tool names.

## Try a simulated task

Send this to `robot_plan_task`.

```json
{
  "goal": "Inspect the rover and look up the tray",
  "tree": {
    "node": "sequence",
    "children": [
      {"node":"condition","check":"battery_ok"},
      {"node":"skill","skill":"inspect_robot"},
      {"node":"fallback","children":[
        {"node":"retry","max_attempts":2,"child":{
          "node":"skill","skill":"locate_object","parameters":{"object":"tray"}
        }},
        {"node":"skill","skill":"inspect_robot"}
      ]}
    ]
  }
}
```

Pass the returned task_plan_id to `robot_execute_task` with dry_run true, the default. This simulates successful conditions and skill results. It demonstrates ordering only. In a live read-only run, locate_object checks stored memory. It makes no fresh visual claim. The fallback above succeeds if inspection succeeds even when the tray is missing. Pick and plant are simulation only. An uncommissioned physical leaf blocks the entire live tree.

- Supported conditions are battery_ok, arm_ready, localization_fresh, map_fresh and obstacle_clear. Physical checks apply independently of tree conditions.
- Trees have a 40-node limit. Retry supports one non-navigation skill and at most three attempts. Completed steps are retained within an attempt. A navigation failure, clearance trip, controller exception, stop or cancellation ends the run. No physical action is automatically retried. Use fallback for recoverable read-only steps. Unresolved normal failures yield needs_help.
- A live run requires operator_confirmed true and the current control token if leased. Base motion always requires a lease. A local worker holds the cooperative action and arm transaction locks. Its run_id is read with `robot_get_task_progress` and cancelled with `robot_cancel_task`. Use robot_stop for an emergency software stop. Loss of the task worker expires the PL motion window. Inspect stopped equipment before starting a new task.
- Progress, evidence, consumed plans and cancellation flags persist in task_runs, task_history and task_cancels under ROVER_RUNTIME_DIR. Progress queries mark interrupted live runs stopped once the action lock is free. There is no automatic motion resume. Never share the control token in a task tree.

## Localization

`robot_localize` reads localization.json. `robot_get_world_state` combines it with platform, controller, battery, clearance, memory and map status. Use one pose producer at a time. Copy localization_config.example.json to localization_config.json and navigation_config.example.json to navigation_config.json locally. Keep verified false during measurement. Use a unique map_id for each coordinate system and mapping session. Invalidate remembered targets after changing map frames.

### Outdoor GNSS and wrist-camera odometry

Use source gnss_vo. The PL environment switch ROVER_GNSS_VO=1 enables the existing UM982 reader and the optional worker. Leave it unset with disconnected hardware. The legacy AUTO code also sees the GNSS module when enabled. Use MANUAL mode for phase 4. The platform_get_gps tool provides raw diagnostic fields and ages. No stub coordinates are used.

Measure the stationary parked J6 pose, carriage, dual-antenna baseline in metres, the heading offset added to receiver heading clockwise from north, valid GNHPR heading quality for this receiver, antenna_xy_m at the positioning antenna relative to the base centre, and surveyed origin [latitude_deg, longitude_deg, altitude_m]. The position reader is planar and uses zero measured altitude. Body coordinates are forward, left, up. R_body_camera and t_body_camera_m map the parked optical frame (right, down, forward) to that body frame. Calibrate with the full chain including carriage. Hold the wrist rigid whenever using these measurements.

The worker uses the existing left depth stream and reports cumulative accepted planar VO distance in vo_distance_m. It tracks range-image features on depth alone. The D435Vo interface also accepts an aligned grayscale image. Motion comes from the inverse fitted point transform with camera offset correction. Featureless planes, repetitive texture, motion blur, moving vegetation, distortion and changes of wrist pose can invalidate this estimate. The estimate needs field testing. A capture that reconfigures the wrist invalidates the session. Recheck park, then restart the producer. Arrival timestamps use the Pi clock. The fusion filter does not perform full sensor latency compensation.

GNSS supplies position and heading only. Outdoor driving also requires a separate trusted, continuously updated, verified local_map.json in that same ENU frame as described in TASK_TOOLS.md. Never refresh an old map timestamp to enable motion. Unknown cells stay blocked.

### Indoor RTAB-Map

**Working Pi desktop setup** — Follow the [standalone D435 guide](mapping/README.md) for the reported Raspberry Pi 5 setup using IR and depth at 640 × 480, 30 Hz, without an IMU or ROS. Run `bash mapping/check_d435_rtabmap.sh --power` to check the Pi during mapping. Close all camera owners before running the full check or using `--launch`. The GUI owns the D435 directly and cannot run alongside PL3.7.py on the same camera. Its database alone does not supply live navigation data.

#### Native Pi bridge with PL owning the camera

See [native mapping and surveys](mapping/NATIVE.md) for the opt-in shared IR and depth worker, swept-volume checks, database management and supervised exploration. Build and test with `bash mapping/check_native.sh`. Keep the desktop GUI closed and live dispatch disabled. Native mode requires its own calibrated profile. The standalone GUI, legacy depth feed, ROS 2 and native producer are separate workflows.

#### ROS 2 integration with PL owning the camera

Use source rtabmap. No GNSS initialization is required. The ROS 2 adapter consumes a live RTAB-Map OccupancyGrid and the matching timestamped transform from the configured map frame to base_link. Supply measured position_error_m, frame, base_frame and topic. Use an axis-aligned rolling grid at most 256 by 256, a synchronized clock, and a unique map_id. Only occupancy value 0 is free. Missing TF, stale data and misaligned frames stop verification. Map and pose timestamps must match. A measured fixed error bound is a commissioning input, not online SLAM covariance. Stop on tracking loss or relocalization and invalidate the map after a coordinate discontinuity.

1. Use ROVER_RTAB_FEED=1 in PL to share the existing wrist depth stream. Set ROVER_MAPPING_RUNTIME to the same private directory for PL and the mapping processes. Create a capture.enabled marker containing a unique session token there only after confirming the arm is parked. Remove it to end capture.
2. In a ROS 2 environment with rclpy, sensor_msgs, nav_msgs and tf2_ros, run `python3 -m mapping.ros_cloud`. Configure RTAB-Map ICP odometry and mapping to use the /farmbot/cloud PointCloud2 topic. Publish the measured base_link to farmbot_camera_mount transform. This scan frame already uses forward, left, up axes. No second RealSense process is needed.
3. Run `python3 localization_producer.py` on the Pi with ROS 2 sourced. It reads the configured grid and TF into local_map.json and localization.json. This requires a running ROS 2 RTAB-Map installation publishing those topics. Check update rates against the configured maximum pose age before considering live motion.

#### Optional depth-only worker with PL owning the camera

Use step 1 above for the PL feed. With the RTAB-Map C++ development package and OpenCV installed, use `cmake -S mapping -B build/mapping`, `cmake --build build/mapping`, then `build/mapping/pl_rtabmap_worker "$ROVER_MAPPING_RUNTIME" /path/to/new.db`. Its status.json is camera-relative diagnostic output only. It cannot authorize navigation. The ROS and native paths require validation on the target installation.

## Commissioning and authorization

Keep ROVER_PHASE4_LIVE unset during all initial checks. Never enable it on the basis of synthetic tests.

1. Independently verify motor directions and the physical stop chain, including link loss and watchdog behavior. Measure actual fixed-speed forward and turn rates in the selected precision mode with the intended load. The Mega accepts F/L/R/S. The speed parameter rejects incompatible measured speeds. It cannot select a continuous motor velocity. Verify stopping distance including command age, processing latency, the 300 ms software motion window, firmware watchdog and coasting.
2. Record separate straight, left and right trials. Use `python3 phase4_calibration.py trials.json` with a JSON array of at least three records per kind. Example record `{"kind":"straight","reference":1.0,"observed":0.98,"seconds":6.2,"stopping_m":0.08}`. Measure displacement in metres and signed turns in radians (positive left). The report never writes or approves configuration. Check slip, blocked turns, headings, localization errors, maximum speed, battery reserve and terrain margins independently.
3. Copy autonomy_envelope.example.json locally to autonomy_envelope.json. Set the measured values, including six parked joints and three reported external axes, rectangular geofence in map metres, footprint including attachments in navigation_config.json, conservative pose and stopping margins, drive mode, reviewer and ISO UTC expiration. The SOC floor cannot be set below 20%. The arm check uses firmware-reported positions. With disconnected encoders it cannot detect mechanical drift. Validate with the robot secured before commissioning. Any unknown safety input must leave the configuration disabled.
4. After independent physical sign-off, live navigation requires verified local files, allow_live_dispatch true, and ROVER_PHASE4_LIVE=1 on PL. This mode disables legacy Tk arm programs. Acquire control with robot_acquire_control, initialize and park the arm and carriage, select the measured precision mode, and issue platform_stop **before** preview. Ensure the robot is stationary. Changing mode, motion command, stop or controller restart invalidates the preview.
5. Preview `platform_goto_pose` with a measured map goal containing x_m, y_m, yaw_deg. Alternatively plan a tree with goto_pose or navigate_to_location (name). The returned routes are snapshots from the current pose. The actual route is recomputed at each navigation leaf. Review the exact tree and the scope of bounded replanning. On the local operator console run `python3 autonomy_envelope.py PLAN_ID PLAN_SHA256` using the returned values. The confirmation grants a single task. Never give a planning agent permission to write configuration, grants or run this authorization command.
6. `robot_auto_approve` checks the plan_id, lease, local grant, current platform state and targets. It cannot issue a grant. Execute using the same plan_id, execute true, operator_confirmed true and control_token for platform_goto_pose, or task_plan_id, dry_run false, operator_confirmed true and control_token for robot_execute_task. Plans expire after five minutes. Physical dispatch rechecks the grant and consumes it before starting. A* uses conservatively inflated cells, pose uncertainty, stopping margin and the full route inside the fence. The worker measures travel and checks the distance budget. It rechecks position and yaw after sending stop. These checks are cooperative and cannot establish physical safety in the absence of independent interlocks. A user with the same file permissions can modify runtime records.

## AR4 arm

`arm_solve_ik` uses six verified standard-DH rows with joint signs and limits bound to ar4_v8_defaults.json. Target position is the J6 flange in millimetres, orientation is Rx Ry Rz in degrees, consistent with ar4_pose_math.py. The bounded numerical search may miss solutions. A nonzero tool transform needs an explicit conversion to the flange target.

`arm_move_cartesian_line` samples a flange line with at most 10 mm translation and 3 degrees rotation per sample, up to 20 segments. It rejects large joint jumps. The firmware interpolates joints between samples, so it does not guarantee an exact Cartesian line. Preview returns a joint sequence and collision assessment. Independent approval still requires measured trajectory_geometry.json, a fresh full trajectory_scene.json, fixed carriage, the existing robot_trajectory.py approval workflow and explicit operator confirmation. Use only the reviewed plan_id when executing. The base task envelope cannot approve arm motion. No autonomous grasp or planting dispatch is enabled.
