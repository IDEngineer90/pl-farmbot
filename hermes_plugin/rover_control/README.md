# rover_control Hermes plugin

## AR4 delayed response and carriage recovery

The normal joint and external-axis speed argument defaults to **25 percent**.
For the navigation parking procedure use speed 25 only after an operator has
approved the physical workspace, load, order and travel path. A requested
speed is not a measured safe speed. The external-axis reply budget is 120 s
at 25 percent by default, scales for lower speeds and is limited to 600 s.
An operator may set `ARM_EXT_MOVE_TIMEOUT_AT_25_S` (120–600) in the Hermes
environment using independently measured full-travel times. This is a
communication deadline, not a safety watchdog or an estimate of standstill.

After an unconfirmed external-axis completion, the serial client refuses
further ordinary commands and the arm state invalidates calibration. Do not
retry, automatically home, change firmware version checks, or use reported
step counts as independent physical position verification. Independently
stop/inspect the robot. Use the existing control lease and request
`arm_initialize(operator_confirmed=false)` from its single hardware-owning
backend. A single typed hello request waits up to 5 s, disregarding only
well-formed, unflagged robot-position replies (and normal telemetry); errors
and alarms fail closed. A valid identity is not a calibration proof.
Initialization preparation may configure parameters but must not physically
home until separately confirmed. After a backend restart the original
calibration rules still apply. There are no firmware request IDs, so this
does not prove arbitrary delayed replies are correlated; inspect failures.

External move success now requires the firmware's six joint readings and
three external targets to agree within 0.1 of the commanded units. This is
a reply-consistency check, not proof of physical completion or collision
clearance. Tests simulate replies and forbid real hardware access.

## Deploying (on the Pi, where Hermes and PL3.7.py actually run)

1. Copy this whole folder to `~/.hermes/plugins/rover_control/`.
2. Set `ROVER_PROJECT_DIR` to wherever this project (`PL/`) lives on the Pi,
   e.g. `export ROVER_PROJECT_DIR=/home/pi/PL` - `tools.py` adds it to
   `sys.path` to import `ARrobots`, `ar4_v8_client`, and read
   `ar4_v8_defaults.json` from there. This must be set in whatever actually
   starts the Hermes PROCESS, not just your interactive shell:
   - If Hermes is started from a login shell (`hermes serve` typed by
     hand), adding the `export` line to `~/.bashrc` (or `~/.profile`) and
     opening a fresh shell is enough.
   - If Hermes runs as a systemd service, `~/.bashrc` is NOT read -
     add `Environment=ROVER_PROJECT_DIR=/home/pi/PL` under `[Service]` in
     its unit file instead, then `sudo systemctl restart <hermes-service>`.
   - Either way, a variable exported AFTER Hermes already started won't
     reach it - restart Hermes once the variable is actually in place,
     and re-run `hermes plugins doctor rover_control` to confirm the
     import error is gone.
3. `hermes plugins enable rover_control`
4. Make sure `PL3.7.py` is already running before any `platform_*` tool is
   called - its control bridge (`start_control_listener()`) is an HTTP
   server those tools POST to at `http://127.0.0.1:8765/command` (JSON body
   `{"cmd": ..., ...}`, same shape as before - only the transport changed).
   `GET /health` is there too, for a quick liveness check (`curl
   127.0.0.1:8765/health`) without dispatching a real command. If the
   server isn't running, every `platform_*` tool returns
   `{"error": "platform bridge unreachable: ..."}` rather than hanging.
   The HTTP server runs on its own daemon thread inside `PL3.7.py`,
   independent of the Tkinter mainloop/motor control loop - one process
   still owns the RealSense, GPS, and base Arduino connections; the HTTP
   layer is just how outside callers reach it.
5. `arm_*`/gripper_* tools don't depend on PL3.7.py running, but they DO
   need nothing else to be holding those ports at the time (don't run
   `ar4_v8_bringup.py` or another AR4 script while Hermes is running).
   Unlike platform_*, these tools share ONE persistent Teensy connection
   and ONE persistent Nano connection for this plugin process's whole
   life (connected lazily on first use, never disconnected per call) -
   see tools.py's header comment for why a connect-per-call design was
   tried first and found unsafe (it let `robot_stop`/`arm_stop` open a
   second, uncoordinated connection to the same port while a move was
   still in flight on the first one). This also means an `arm_stop` or
   `robot_stop` call can genuinely interrupt an in-flight
   `arm_move_joints`/`arm_move_cartesian` call, since both now operate
   on the same object.
6. `arm_get_ext_axes`/`arm_move_ext_axes` control J7/J8/J9 - a
   dig/slide carriage mechanism, separate from the 6-DOF arm's J1-J6 -
   previously only reachable via the standalone `ar4_home_789_run.py`
   script (still true for the dig sequence/seedling program, but NOT
   for homing anymore - see point 7 below). Units are
   firmware "position" values: 0 = homed at the limit switch, the
   configured `axisLimPos` (from `config_ext_axis`) = fully extended -
   not raw motor steps or mm. `arm_move_ext_axes` lets any of
   `j7`/`j8`/`j9` be omitted, holding that axis at its current reading
   instead of moving it (so moving J9 alone doesn't also re-home J7/J8).
   Loosely bounds-checked against this robot's saved `config_ext_axis`
   length values in `ar4_v8_defaults.json` - that same file flags
   `J9length` as not yet independently bench-confirmed, so treat a
   rejection near that boundary as "check the real rail length," not
   necessarily "the agent asked for something impossible."

   **Fixed while adding this**: upstream `ARRobot.move_joint_angles()`
   always sent `j7`/`j8`/`j9` as hardcoded `0` in every `move_joints`
   call (the firmware's `j` field is 9 absolute targets at once, not
   6 + "leave the rest alone"). That was harmless only because nothing
   previously moved the external axes off zero - once `arm_move_ext_axes`
   exists, every subsequent `arm_move_joints` call would otherwise
   silently snap J7/J8/J9 back to 0 mid-task. `ar4_v8_client.py` now
   overrides `move_joint_angles()` to read and echo back the live
   ext-axis position instead, so a plain 6-DOF move leaves J7/J8/J9
   wherever they actually are.
7. `arm_home` runs the full homing/calibration sequence over the v8.1
   JSON `calibrate` command (`AR4RobotV8.home_robot()`) instead of
   `ar4_home_789_run.py`'s old "LL" serial commands - the first part of
   that script to actually move to the shared `ARRobot`/`AR4RobotV8`
   client. Runs each axis group as its own `calibrate()` call, in the
   fixed order implemented by the Pi client: J9
   alone, then J7+J8 together, then J2 alone (**must** run before J1 -
   homing J1 and J2 together risks a real collision on this robot),
   then J1+J3 together with this robot's real `J1calOff=12.0`, then
   J4+J5 together, then J6 alone.
   The tracked defaults file retains historical homing documentation;
   the six-stage runtime implementation above is authoritative.
   Independently verify staged swept paths before physical homing.
   Deliberately does NOT expose raw `calibrate(stage1=..., offsets=...)`
   to the agent - that would let an unsafe grouping/order be requested
   by mistake, which is exactly what the fixed sequence exists to
   prevent. Stops after the first stage that errors or times out rather
   than continuing past a faulted stage; set `include_ext_axes=false`
   to home only the 6-DOF arm and skip J9/J7/J8.
8. `arm_home_ordered` - **"ordered homing"** - homes one or more
   SPECIFIC joints independently (`AR4RobotV8.home_joints_ordered()`)
   instead of the full sequence - e.g. just rehome J3 if its position
   looks wrong, without touching the rest. Each requested joint runs
   as its own separate `calibrate()` call (never combined with another
   axis in the same call), always in the fixed relative order
   `9,7,8,2,1,3,4,5,6` regardless of what order they're passed in - so
   J2 is always homed before J1 if both are requested, same safety
   requirement as `arm_home`, just enforced by never combining them
   instead of by a specific batching. Prefer `arm_home` for a full
   homing pass (fewer round trips, uses the documented-safe groupings);
   use this one for a partial/arbitrary rehome where that J1/J2 ordering
   still matters (i.e. the robot is set up as a digger).
9. `arm_home_joints` homes a single joint, or any number together, in
   ONE combined `calibrate()` call (`AR4RobotV8.home_joints()`) -
   exactly the set given, no forced order, no splitting.
   **Deliberately skips the J1/J2 safety ordering `arm_home_ordered`
   enforces** - only use this when the robot is NOT currently set up
   as a digger (no dig/slide carriage attached), i.e. when that
   specific collision geometry doesn't apply. This exists for
   non-digger configurations where arm_home_ordered's one-axis-at-a-time
   approach is unnecessary overhead; if there's any doubt about the
   current setup, use `arm_home_ordered` or `arm_home` instead.

## Deliberately NOT included as tools (see plugin.yaml's trailing comment)

- Dig sequence / seedling program - still on the old
  `ar4_home_789_run.py` client, not migrated to `ARRobot`/`AR4RobotV8` yet.
  (Homing itself has been migrated - see `arm_home` above.)
- `calibrate`/`update_params`/`config_ext_axis`/`zero_j7-9` - setup-only,
  bench-test territory (`ar4_v8_bringup.py`), never LLM-callable. (Normal
  J7/J8/J9 motion IS callable - see `arm_get_ext_axes`/`arm_move_ext_axes`
  above - just not re-configuring the axis length/rotation/steps or
  re-zeroing it.)
- Raw continuous drive/third-motor - the bridge caps every pulse at 2s
  regardless of what's requested; there's no "drive forever" tool.

## Vision (platform_capture_image / platform_get_depth / platform_describe_image)

1. Call `platform_capture_image` - saves a color JPEG and a colorized
   depth-visualization PNG under `PL/captures/` on the Pi, returns a
   `capture_id` along with both paths.
2. For object recognition/description, call `platform_describe_image`
   with `color_image_path` (or call it with no `image_path` at all -
   it captures its own fresh image first, so it doesn't require step 1
   to have happened). This sends the image to Moondream, a
   vision-language model running via Ollama on a SEPARATE machine on the
   network (a laptop, not the Pi - see `OLLAMA_URL`/`OLLAMA_MODEL` env
   vars in `tools.py`), and returns a natural-language description.
   Deliberately reads the already-saved file (raw bytes -> base64) rather
   than opening its own RealSense connection the way a standalone capture
   script would - a second, independent `pipeline.start()` while
   `PL3.7.py`'s is already running would race it, the same class of
   problem the Teensy connect-per-call bug was (see tools.py's header
   comment) - and it never touches PIL/Pillow either, so it's unaffected
   by dependency issues in any other vision plugin.
3. For a pixel Moondream (or any other description) calls out, call
   `platform_get_depth(capture_id, x, y)` - **always pass the same
   capture_id**, not an assumption that it was the latest capture - to
   get the real-world distance at that pixel, read from that exact
   capture's depth frame.

### Why `capture_id`, not "the last capture"

An earlier version of this just kept one "most recent capture" slot, so
a second `platform_capture_image` call (from this tool or anything else
sharing `PL3.7.py`'s bridge) would silently invalidate an in-flight depth
lookup for the first one. `PL3.7.py`'s bridge now keeps a small cache of
recent captures keyed by `capture_id` (`_captures` dict), so multiple
captures can be outstanding at once without clobbering each other.

### Cleanup

Each cached capture (in-memory depth frame + its two files on disk) is
evicted together - one policy, not two separate ones to keep in sync:
- age: older than `CAPTURE_TTL_S` (300s / 5 min)
- count: oldest beyond `MAX_CAPTURES` (10), regardless of age

Eviction runs lazily at the start of every `capture_image` call (no
separate cleanup thread/timer). A `capture_id` outside that window comes
back from `platform_get_depth` as "unknown or expired" - the agent's cue
to capture again, not an error to retry blindly.

## Mission tracking

Two levels, kept deliberately distinct:

- **Mission-level lifecycle** (`mission_create`, `mission_start`,
  `mission_pause`, `mission_resume`, `mission_cancel`,
  `mission_get_progress`): `not_started -> running -> paused -> running
  -> cancelled/completed`. `mission_pause`/`mission_cancel` also stop the
  platform for real - not just a status flag - since there's no point
  calling either while the robot keeps driving. `mission_create` lets the
  agent define a mission from an explicit task list instead of the
  `mission.json` file on disk (doesn't touch that file); `mission_reset`
  reloads `mission.json` fresh instead. Task-level calls
  (`mission_start_current_task`/`mission_complete_task`) are rejected
  while the mission isn't `running`.
- **Task-level status** (`mission_start_current_task`,
  `mission_complete_task`): `pending -> in_progress ->
  done/failed/skipped` for whichever task is current. Completing the
  last task automatically marks the mission itself `completed`.

Both persist together to `PL/mission_state.json` so progress survives a
restart. Deliberately simpler than - and separate from - `gnss_rtk.py`'s
old `waypoint_index`/`save_progress()`:

- That old mechanism only ever advanced inside `autonomous_loop()`'s
  GPS-fix branch (dead today - GPS is stubbed, see
  `_GNSSDisabled`/`platform_get_gps`) and only tracked a single integer,
  not per-task status.
- This one is advanced EXPLICITLY by a tool call
  (`mission_start_current_task` / `mission_complete_task`), not
  auto-detected by distance-to-waypoint - works the same whether or not
  GPS is live, and the agent decides when a step is actually finished
  rather than the system guessing from position. When GPS comes back,
  this doesn't need to change; a `"goto"` task's completion would just
  also be callable from `autonomous_loop()` reaching the waypoint, same
  as any other completion.
- `mission_complete_task` writes a `robot_log_event` record automatically
  (`task: "mission:<task_id>"`) - one call covers both, not two.
- `mission_reset` reloads `mission.json` fresh and resets every task back
  to pending - for starting the same mission over, not resuming one.
  A saved `mission_state.json` is only trusted on startup if its
  `tasks`/`tasks_spec` lengths still agree with each other (a
  self-consistency check, not a re-check against the live `mission.json`
  file - a `mission_create`'d mission is expected to differ from it).

## History (robot_log_event)

Separate from the capture cache above on purpose - `_captures` is a
short-lived working cache (evicted after 5 min / beyond 10 entries),
this is a permanent, append-only record of significant moments, meant to
accumulate indefinitely:

- Each call appends one line to `PL/history/events.jsonl` (JSON Lines -
  one record per line, safe to append across restarts, easy to load
  later as a dataset for agent development or to review a run).
- Pass a `capture_id` from a still-live `platform_capture_image` call to
  copy that evidence into `PL/history/` permanently (`evt_<id>_color.jpg`
  / `evt_<id>_depth.png`) - separate copies from the ones in
  `PL/captures/`, so `_evict_old_captures()` deleting the originals later
  never touches the archived copies.
- An expired/unknown `capture_id` still logs the event (task/outcome/
  notes are never lost), just without images - `images_available: false`
  in the record says so.
- Nothing in `PL/history/` is ever auto-deleted. Unlike `PL/captures/`,
  this WILL grow unbounded by design - it's meant to be reviewed/rotated
  by a human, not cleaned up automatically, since the whole point is not
  to lose it.

## Stubbed tools (hardcoded data, not live)

- `platform_get_gps` - the real RTK unit is damaged/disconnected right now.
  Returns a fixed placeholder dict (`"mock": true`) instead of calling the
  bridge at all. `tools.py`'s `platform_get_gps()` has the exact 3-step
  swap-to-live-data instructions in a comment once the hardware is back -
  do that instead of writing a new tool when the time comes, so Hermes's
  existing tool-call history/behavior around it carries over unchanged.

## Known gaps carried over from where this was built

- `platform_get_status` doesn't include obstacle distances - they're local
  to `autonomous_loop()` in `PL3.7.py`, not published anywhere the bridge
  can read them yet.
- `NANO_PORT` in `tools.py` is still the same unconfirmed placeholder
  (`/dev/ttyUSB1`) noted in `planting_sequence.py`.
- `arm_move_cartesian`'s reach check is a loose ~900mm straight-line sanity
  bound, not real reachability - the firmware's own kinematic-error
  reporting is the actual check.

### AR4 without connected encoders (current hardware)

During `arm_initialize`, the client reads the host-only
`encoder_loop_mode` field in `ar4_v8_defaults.json`. It is a six-character
J1–J6 string: `1` selects open-loop step tracking, `0` selects encoder
discrepancy monitoring. This specific robot currently has no connected
encoders, so the configuration is `111111`. When the field is absent,
the client defaults to `000000`.

The official v8.1 firmware reads `loop_mode` on each supported motion
command, rather than as part of `update_params`. The client injects the
loaded setting in every supported motion payload. Initialization includes
the configured mode in its response and logs; it is not a firmware
readback. The existing encoder scaling values are unchanged. Encoder-based
position correction and unsupported debug/SD playback moves are refused
when any joint is open-loop.

**Open-loop positions are step-count estimates, not physical measurements.**
The encoder discrepancy check cannot detect missed steps on these axes.
Keep homing, E-stop, joint limits, and all fault/READY gates in place.
Never ignore an EC/EB flag if one is received. Before a physical test,
review the local configuration and verify the workspace is clear. After
installing encoders, set the mode for only those connected, validated axes
to zero and reinitialize with operator confirmation.

### Relative single-joint movement

For "move joint 3 by five degrees", call the registered tool:

```json
{"tool":"arm_move_joint_relative","joint":3,"degrees":5,"speed":5}
```

Joint numbers are **1–6**, angles are signed degrees (negative reverses
direction), and speed is percentage of maximum (default 5). The controller
reads one live firmware position, computes the selected joint target, keeps
the other five joint angles and J7–J9 targets unchanged, and sends one
nine-axis command through the existing configured encoder loop mode. It
requires READY and J1–J9 calibrated, finite position feedback, and valid
configured limits. It refuses a target outside limits rather than clamping,
does not home or clear alarms automatically, and never retries movement.
Other concurrent arm transactions in the same plugin process return
`ARM_BUSY` rather than queue. Use a single controller process owning the
Teensy serial connection; this is not a cross-process lock. Explicit
`arm_stop`/`robot_stop` requests invalidate calibration and can interrupt
the pending relative move without waiting for the transaction lock.
A software stop request is not proof that physical motion stopped; use the
hardware E-stop for urgent safety.

Results distinguish requested targets from firmware-reported positions.
With encoders disconnected, the report is based on step counts, not
independent physical measurement. Clear the workspace and validate small
moves on hardware; joint limits are not collision avoidance.

## Deterministic operator tools (phase 2)

New tools: `arm_move_joint_absolute`, `arm_move_relative_xyz`,
`arm_save_position`, `arm_move_to_saved_position`, `arm_check_movement`,
`platform_check_clearance`, `robot_get_state`, `robot_acquire_control`,
`robot_release_control`.

Restart **both PL3.7.py and Hermes** after updating the repository. No
firmware change is required. Run one serial-owning rover_control
controller process for the Teensy/Nano. Each tool's runtime data lives in
`$ROVER_RUNTIME_DIR` (default `$ROVER_PROJECT_DIR/.robot_runtime`, Linux).
Back up positions if desired; do not commit the control token or approvals.

### Joint control and named positions

```json
{"joint":5,"degrees":45,"speed":5}
```

Use the above args with `arm_move_joint_absolute` to set just J5. The
existing relative-joint dispatch/readback checks, J1–J9 readiness,
limits, stop generation and configured loop mode are shared. This is
joint-limit validation, not collision checking. Confirm the workspace
is clear before any direct joint motion. All positions reported by
encoder-free joints are step-count estimates.

```json
{"name":"navigation"}
```

Use with `arm_save_position` (overwrite requires explicit
`overwrite:true`). `robot_get_state` lists saved names. Save only a
stationary, calibrated arm; the record includes J1–J6, J7–J9, flange
pose, loaded configuration fingerprint and timestamp. Saving a pose
does not approve any path to it. Recall requires the same carriage
position and configuration; it never moves the carriage unexpectedly.

### Cartesian offsets and saved-position recall: preview by default

Call `arm_move_relative_xyz` with `{"z":30,"frame":"base","speed":5}`
or `arm_move_to_saved_position` with `{"name":"navigation"}`. The
preview returns a plan ID, hash, start/target, speed and path type.
`arm_check_movement` also provides read-only previews: use
`kind:"relative_xyz"`, `kind:"saved_position"`, or
`kind:"joint_absolute"` with the relevant arguments. Cartesian
translation is in **base-frame mm**, with existing flange orientation
held; it is a firmware move_j (joint-interpolated, NOT a guaranteed
straight line). Tool-frame motion is deliberately unsupported until
its transforms are verified. The 900 mm check is only a loose reach
sanity bound; no inverse kinematics solver or collision map is included.

**Do not execute a preview.** A trusted independent trajectory validator
must review the exact plan (including IK branch, robot/carriage geometry,
joint limits, swept path, scene obstacles and firmware motion mode).
The validator must write an approval record at the preview's
`approval_file` path using this contract:

```json
{"plan_sha256":"exact hash from preview","path_validated":true,"validator":"trusted validator identifier"}
```

No automatic validator is bundled, and no Hermes tool creates approval
records. Do not generate these records merely to unblock a move. The
approval file is a local cooperative trust boundary, not a cryptographic
attestation against agents with arbitrary shell/filesystem access.
Restrict filesystem permissions and validator access in a deployment.
Without a genuine independent approval, execution is refused.
A plan expires after five minutes, is single-use, and is rejected if
start pose, calibrated state, control lease, configuration, stop
generation or suggested execution arguments change. Only after an
operator confirms the validated path remains clear, call the respective
tool with:

```json
{"execute":true,"plan_id":"ID from the approved preview","operator_confirmed":true}
```

The execution uses the exact approved target and speed, preserves the
external axes, verifies the firmware-reported endpoint and invalidates
calibration on uncertain dispatch/result. No retry or automatic homing.

### RealSense and consolidated state

`platform_check_clearance` reads the current depth-only frames from
PL3.7.py's existing pipeline with `clearance_m` default 0.6. It reports
left/center/right camera sectors with nearest valid distance, valid
pixel fraction, and clear/blocked/unknown. Missing or stale depth and
insufficient valid pixels are unknown, not clear. A wrist-mounted
camera must be in its verified navigation pose; the result is a
camera-frame diagnostic, not a swept-volume clearance or navigation
permission. Existing obstacle-stop logic stays in place.

`robot_get_state` combines platform status, latest clearance, battery
data (older than 30 s is stale and excluded from current readings),
arm controller state, saved names and the current lease owner. It does
not request live arm angles or reconnect serial.

### Cooperative control ownership

For several Hermes agents sharing the same Pi controller, set
`ROVER_REQUIRE_CONTROL_LEASE=1` in their service environment if every
protected action must have a lease. Default behavior is backward
compatible: no token required while no lease exists. Once acquired,
even old motion/home/gripper/mission-start tools require the holder's
`control_token`. Acquire with `{"owner":"operator"}`. Do not share
the token in a group chat. Pass it to action tools; read-only status
and explicit stop/pause/cancel/maintenance requests remain available.
Release with `{"control_token":"your token"}`; this refuses while
another protected call is active and requests wheel/auxiliary-motor
stop from the updated bridge before relinquishing the lease. A stop
acknowledgement is not proof of physical standstill.

The persistent shared lease and nonblocking Linux file lock coordinate
cooperative calls using the **same local runtime directory**. There is
no automatic expiration, takeover, or queued movement. If the owner
crashes, stop and physically secure the robot, verify no controller
transaction is active, then have an operator recover the orphaned
control record locally; never let another bot delete it automatically.
Independent serial writers, direct UI or HTTP/legacy scripts, and
agents with arbitrary filesystem access are not governed by this lease;
do not run several serial-owning Hermes processes. Use one controller
gateway and route operator calls through it. The lease is not a hardware
interlock or replacement for the physical E-stop.

## Task-level tools (phase 3)

See [TASK_TOOLS.md](../../TASK_TOOLS.md) for all 27 registered task tools,
independent conservative joint-path validator, verified map/pose data
contracts, persistent memory, read-only/simulation skill state machine
and synthetic Ollama tool-call benchmark. Physical metric motion, live
localization, automatic Cartesian IK/grasp trajectories and autonomous
physical skills still require commissioning; these tools do not bypass
those prerequisites.

## Optional EmbeddingGemma 2 shared memory

See [SEMANTIC_MEMORY.md](../../SEMANTIC_MEMORY.md) for MSI installation, Pi
outbox synchronization and usage. Configure `ROBOT_MEMORY_URL` and
`ROBOT_MEMORY_TOKEN` in the environment of Hermes **and** the Pi
synchronizer. The original symbolic memory remains available without the
MSI service. The Pi loads no embedding model. No camera or actuator is opened
by memory tooling.

## Wrist camera surveys

See [AR4 stationary scanning](../../ARM_SCANNING.md) for taught views, preview, operator review, interruption recovery and selective MSI memory export. Physical scanning is disabled by default.
