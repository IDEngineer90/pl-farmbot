# Task-level robot tools (phase 3)

All 27 names are registered in rover_control. This phase adds real
deterministic planning, storage, simulation/diagnostics and a gated joint
sequence executor. It does **not** commission closed-loop base motion,
Cartesian IK paths, autonomous picking/placing, physical skill execution,
or a live SLAM/scene producer. These remain deliberately unavailable until
the robot is calibrated and localized. Do not interpret a preview, model
answer, plan, or simulation as authorization to move.

Restart Hermes after installing. The existing PL3.7 bridge from phase 2 is
used without a new camera/serial owner. No firmware change is needed.
Run one serial-owning gateway; use the phase-2 action lease with the same
runtime directory. Stop/physical E-stop remain outside the lease.

## Arm tools

- `arm_validate_trajectory(plan_id)`: independently evaluate a previously
  previewed saved-position or joint-sequence path with local measured
  geometry and a fresh complete scene. Returns diagnostic pass/fail; never
  writes the approval file. Cartesian move_j paths cannot yet be certified
  by this checker because the firmware IK branch and swept path are unknown.
- `arm_execute_sequence(waypoints, speed=5)`: preview 1–20 absolute J1–J6
  angle lists. Holds J7–J9, validates limits and uses the existing stop
  generation, calibration state, open-loop mode, readback and lease. After
  an independent local approval, the operator can authorize execution with
  `execute:true, plan_id, operator_confirmed:true`. Revalidates the exact
  starting state, approval, each segment and fresh scene. Single use, no
  automatic retry. Scene change between segments blocks further movement;
  final firmware readback is not independently measured joint motion.
- `arm_approach_object`, `arm_pick_object`: stationary-confirmed RGB-D
  object observations via existing hand-eye/Moondream adapter and candidate
  grasp geometry. Return preview poses/steps only. No IK, no automatic
  gripper or arm action.
- `arm_place_object(target_base_mm, approach_mm=80)`: compute candidate
  flange poses from calibrated TCP offset, preserving orientation; preview
  only. No object contact or path validation.
- `arm_verify_grasp(object, stationary_confirmed)`: fresh visual
  held/empty/unknown observation from configured vision model. A single
  image cannot verify actual holding force/contact; `grasp_verified`
  remains false.

### Commissioning independent trajectory checks

Copy `trajectory_geometry.example.json` to `trajectory_geometry.json`
on the Pi. The example intentionally contains **no assumed dimensions**.
Independently verify six standard-DH rows
`[a_mm,d_mm,alpha_deg,theta_offset_deg,joint_sign]`; this includes the
actual wiring directions, zero offsets, base/carriage frame, link and tool
geometry. Fill capsules (one or more per link including stationary base
link 0) with `{"link":1,"a_mm":[...],"b_mm":[...],"radius_mm":...}` in
that link's DH frame. Capsule envelope must include gripper, camera, tools,
attachments, cable allowances and calibrated uncertainty. Set reviewed
contact-pair exclusions only for real allowed contacts, and positive
uncertainty margin. The broad conservative AABB method can reject valid
moves; never loosen coverage/exclusions just to get a pass. It bounds all
independent joint combinations between endpoints (not just a few sampled
poses). It is not a safety-rated robot collision controller.

Use a trusted, separately commissioned scene producer to write
`$ROVER_RUNTIME_DIR/trajectory_scene.json` (default runtime is
`$ROVER_PROJECT_DIR/.robot_runtime`) atomically. Contract:

- `coverage_verified:true` only if complete relevant obstacle coverage
  and workspace bounds are independently verified in stationary arm base
  frame; unknown space is not verified free.
- `frame:"ar4_base"`, `timestamp` Unix seconds, fresh within 5 seconds.
- `config_sha256`: SHA-256 of active calibrated ar4_v8_defaults.json;
  `ext_axes`: exact J7–J9 positions.
- `workspace_mm`: two vectors (min and max) bounding verified workspace;
  `obstacles_mm`: list of such occupied AABBs. An empty list must mean
  independently verified empty workspace, not missing sensor data.

After obtaining a preview and a genuine pass, a human/trusted validator can
run **outside Hermes** from the project directory:

```sh
python robot_trajectory.py PLAN_ID
python robot_trajectory.py PLAN_ID --approve
```

The second command only writes an approval after revalidating the exact
fresh plan and scene. Do not run it automatically to bypass review.
Geometry/scene content hashes (excluding the refreshed scene timestamp)
are tied to approval and checked again on local-approved dispatch. Existing
external-validator approvals use the phase-2 contract; local approvals do
not support Cartesian plans. Both require explicit operator authorization.
No continuous safety-rated swept-volume monitoring is provided during a
firmware segment. Ensure workspace is isolated and physical E-stop ready.
The local files are a cooperative trust boundary, not protection against
arbitrary shell/filesystem access.

## Platform tools and localization (deferred commissioning)

`platform_calibrate_motion` records **already measured** directional
timed-drive samples. Example args `{"direction":"forward","duration_s":2,
"measured":0.5,"operator_confirmed":true}` means the human independently
measured 0.5 m in that pulse. For left/right measured is degrees.
It records a robust median rate and observed relative spread; even three
consistent samples are not verified step counts. It does not move the
platform or auto-calibrate. The bridge does not provide counted motor steps
to these tools, so no step/distance ratio is invented.

`platform_move_distance` / `platform_rotate_degrees` return signed
distance/angle, an available rate estimate and route preview where
appropriate. They **never send motor commands**. No timer-driven fallback
for missing localization. A verified closed-loop motor controller is still
required; do not translate the suggested durations into blind drive calls.

`platform_navigate_to_location`, `platform_approach_object`,
`platform_explore_area` use conservative inflated occupancy-grid A*
planning. Unknown/occupied cells and map boundaries are blocked. Object
approach uses its last-known mapped location, not live verified object
coordinates. Exploration chooses a reachable known-free observation cell
near unknown space, not a route into unexplored space; actual visibility
and turns are unverified. Route previews are not physical dispatches.

Commission the live map/localizer later. Copy
`navigation_config.example.json` to `navigation_config.json`; fill
independently measured circular swept footprint including parked wrist and
attachments, max position error and reviewed `verified` flag.

Trusted producers must atomically update these runtime files:

- `local_map.json`: `{"verified":true,"map_id":"stable-map-id",
  "timestamp":UNIX_SECONDS,"resolution_m":RESOLUTION,
  "origin_m":[X,Y],"cells":[[...] ]}`; rows y then columns x (increasing
  base map coordinates), -1 unknown, 0 free, 1 occupied. Maximum 256x256,
  resolution 0.01–1 m, fresh within 5 seconds. Verified means real measured
  map in the coordinate frame, not a fabricated grid.
- `localization.json`: `{"verified":true,"map_id":"same-id",
  "timestamp":UNIX_SECONDS,"x_m":X,"y_m":Y,"yaw_deg":DEG,
  "position_error_m":ERROR}`; yaw positive CCW from map x, fresh within 2
  seconds. Actual error must be within configured bound.

These tools do not supply RTAB-Map/SLAM or publish live localization.
Grid footprint inflation is deliberately conservative and read-only.

## Memory

- `robot_remember_location(name, note, use_current_pose=true)` stores a
  mapped location when the verified localization contract is available;
  otherwise symbolic note only. Explicit overwrite required.
- `robot_remember_object(object, location, note)` stores last-known
  named location with timestamp; old observations archived. Does not invent
  object coordinates or claim current visibility.
- `robot_find_object(object, verify=false)` looks up last report; optional
  stationary-confirmed fresh object observation via existing adapter.
- `robot_get_local_map(save_as, include_grid=false)` summarizes current
  verified map, optionally saves a snapshot. Stale/missing map is an error.
- `robot_compare_environment(before, after)` compares co-aligned named
  snapshots (after optional, uses fresh current grid), separating known
  occupancy changes from unknown transitions.

Memory and run records persist in the private runtime directory.

## Skills and learning

`robot_list_skills`, `robot_validate_skill`, `robot_execute_skill`,
`robot_get_skill_progress`, `robot_cancel_skill`, `robot_test_skill`
provide a fixed task state machine. No arbitrary shell/tool dispatch.
Default dry-run simulates steps without hardware. Live execution is
restricted to **read-only** inspect_robot and locate_object (explicit
stationary confirmation for fresh RGB-D, action lease where required).
Live read-only jobs return run ID, progress is persisted; cancellation is
cooperative before next step, not hardware stop. Physical navigation,
pick_object and plant_seedling are named preview/simulation skills only.
A preview or simulated completion is not a physical success.

`robot_test_skill` injects failure at each step of the same state machine
to check abort behavior. `robot_learn_from_failure` and
`robot_suggest_improvement` analyze fault log and non-simulated failed
runs; no auto-changing code or safety settings.
`robot_evaluate_performance` reports actual recorded read-only and
simulated run statistics; physical task success and Wh/task remain null
until separate physical task evidence is collected.

`robot_compare_models` accepts 1–3 exact installed Ollama tags, e.g.
`{"models":["gemma4:e2b","gemma4:e4b","robot-qwen:latest"]}`.
It sends five synthetic prompts per model to the configured Ollama server
and strictly compares function name and arguments. No tool executes, never
loads a physical controller, and no benchmark speeds/reliability are
invented. Benchmark can take minutes; test one model at a time on busy
servers. This is not a benchmark of real robot success.

## Tests

`test_task_tools.py` adds synthetic geometry, occupancy map, memory,
calibration recording, simulated path execution, skill abort/cancel,
and mocked model-call scoring tests. Existing controller tests use fake
serial. No actual hardware, camera, remote model or localization tested.

## Optional shared semantic memory (phase 4)

See [SEMANTIC_MEMORY.md](SEMANTIC_MEMORY.md). When configured, remembered
locations/objects are queued for the MSI memory service. Semantic results
are additional last-known candidates only, never localization evidence,
current visibility or authorization to move. The original local map and
symbolic-memory contracts, and all physical execution restrictions, remain
unchanged.
