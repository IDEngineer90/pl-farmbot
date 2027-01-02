# Goal coordinator: v0.1

This adds an independent, persistent goal-level loop to the existing PL project.
It does not replace the Raspberry Pi supervisor, MissionTracker, task_tree,
rover_control, camera tools, serial controllers, or Hermes profiles.

## What it does now

- Stores typed objectives and their prioritized plans in SQLite (WAL, durable
  checkpoints), independent of Paperclip, a model subscription, or a chat.
- Produces the existing `mission.json` structure for GPS waypoints and the
  existing `task_tree.py` format for map-frame navigation, object lookup,
  grasp and planting objectives.
- Runs contract-level simulations against the existing task-tree executor and
  explicit waypoint fixtures. It can inject a failed step and retain evidence.
  This is not a robot dynamics simulator or a demonstration of accuracy.
- Observes the existing local PL bridge (RTK telemetry) and the existing
  supervisor socket (system, battery, depth, watchdog, localization and
  faults). Checks raw GPS position, heading, RTK FIXED and sample age.
  A fresh raw fix is **not** the same as a commissioned navigation pose.
- Schedules read-only diagnostics at a configurable interval.
- Retries an unsuccessful observation once, records blocked/unknown outcomes,
  does not replay an interrupted step automatically, and records deduplicated
  improvement proposals. It never edits or deploys its own software.
- Produces an exact handoff for the existing approved task executor and can
  track an independently dispatched live run by matching its goal, tree, map
  and run history. The handoff does not grant motion authority.
- Optionally exposes two Hermes plugin tools, `goal_submit` and `goal_status`.
  Install only in roles that need coordination (Operator/Mission Analyst).

## Local tests (no hardware)

From the repository root:

```bash
python3 -m unittest discover -s tests -p 'test_goal_coordinator.py' -v
```

Try a separate database to avoid mixing real and simulated records.

```bash
DB=/tmp/pl-goal-demo.sqlite3
python3 goal_coordinator.py --db "$DB" submit waypoints --params '{"waypoints":[{"lat":40.0,"lon":-75.0,"radius_m":0.25},{"lat":40.00003,"lon":-75.0,"radius_m":0.25}]}'
python3 goal_coordinator.py --db "$DB" tick
python3 goal_coordinator.py --db "$DB" tick
python3 goal_coordinator.py --db "$DB" tick
python3 goal_coordinator.py --db "$DB" status
```

The coordinates above are **fictional test data**, never live targets.
The resulting state is `simulated`, never `completed`.

For an injected obstacle/failure contract test, use a new database:

```bash
DB=/tmp/pl-goal-failure-demo.sqlite3
python3 goal_coordinator.py --db "$DB" submit waypoints --params '{"waypoints":[{"lat":40.0,"lon":-75.0,"radius_m":0.25}]}'
python3 goal_coordinator.py --db "$DB" tick
python3 goal_coordinator.py --db "$DB" --inject-failure gps_waypoint tick
python3 goal_coordinator.py --db "$DB" status
```

The goal becomes `blocked` with an improvement proposal. Repeat with a fresh
database, or use `retry GOAL_ID` without failure injection, to test recovery.

## Stationary Pi integration

Review the branch and transfer **only the new files** to
`/home/pi/Desktop/PL` if the Pi checkout has local modifications. Do not merge
blindly over working files. Preserve the existing Hermes models, gateway and
agent profiles.

From the project root with the same Python/environment used by PL:

```bash
cd /home/pi/Desktop/PL
export ROVER_PROJECT_DIR="$PWD"
# Preserve the runtime used by existing rover_control/supervisor, if different.
# export ROVER_RUNTIME_DIR=/actual/robot/runtime
python3 goal_coordinator.py --mode observe submit gps_check
python3 goal_coordinator.py --mode observe submit inspect
python3 goal_coordinator.py --mode observe serve --interval 2 --monitor 60
```

From another terminal with the same environment:

```bash
cd /home/pi/Desktop/PL
export ROVER_PROJECT_DIR="$PWD"
python3 goal_coordinator.py --mode observe status
```

This will not open any serial port or start any motor. The PL loopback bridge
at port 8765 and the existing supervisor's UNIX socket must already be
running, with the GNSS readout enabled in the existing controller. Missing
backend or hardware is reported truthfully. Press Ctrl-C to stop this loop.

Once the foreground loop has been verified, a dedicated user systemd service
can run the same command. Use the actual project path, venv Python and runtime
environment; do not start a second copy of PL. No unit is enabled automatically.

## Existing reviewed executor integration

For a map-frame objective, submit:

```bash
python3 goal_coordinator.py --mode observe submit goto_pose --params '{"x_m":1,"y_m":2,"yaw_deg":0,"map_id":"REPLACE_WITH_COMMISSIONED_MAP_ID","max_speed_mps":0.1,"tolerance_m":0.1}'
```

This is an example, not a commissioned target. Replace every quantity with
a reviewed target within the active navigation envelope. The supervisor must
show no faults; otherwise the goal is blocked. When it reaches
`awaiting_executor`, use its `detail.handoff` arguments with the existing
`robot_plan_task`. Existing local operator review, map and route checks,
lease, task grant and motion watchdog must all remain enabled. Independently
dispatch via the original executor only when commissioned. Then attach the
real executor run ID:

```bash
python3 goal_coordinator.py --mode observe attach-run GOAL_ID RUN_ID
```

The coordinator polls persisted `task_runs` and `task_history`, checks exact
goal/tree binding, map identity and live/dry-run status, and only treats the
existing executor's terminal `done` as completion. Missing evidence remains
unknown. Cancel an existing physical run with the **original executor**,
not the coordinator's queue cancellation.

## Optional Hermes plugin

The `hermes_plugin/goal_queue` directory follows the repository plugin entry
point and manifest pattern. Configure it using the installed Hermes profile's
normal plugin installation mechanism, with `ROVER_PROJECT_DIR` and
`ROVER_RUNTIME_DIR` matching the coordinator daemon. Keep existing robot-role
toolsets intact. Include `goal_queue` in the desired profile's effective
toolsets and verify both tools with `hermes -p PROFILE prompt-size`.

The plugin queues **observe-mode** objectives and reads progress. It does not
start the daemon, issue motion, grant leases, retrieve credentials or invoke
arbitrary commands. No existing Hermes configuration is modified.
The daemon and the plugin must share the default observe database, not
different custom `--db` paths.

## Remaining commissioning gap: GPS motion

Repository evidence: `PL3.7.py` exposes `get_gps` and MissionTracker
lifecycle commands, but its legacy AUTO loop reads `gnss_rtk.MISSION` and
`waypoint_index`, not MissionTracker's dynamically created task list.
Additionally legacy AUTO can switch to VISION_NAV on loss of GPS heading/fix.
The Phase 4 task executor in `autonomy_tools.py` handles verified local
map-frame goals, not latitude/longitude waypoints. A successful mission
creation response therefore cannot establish that the physical controller
will follow those coordinates.

The coordinator intentionally blocks physical GPS dispatch, and reports
pick/plant as uncommissioned. Next implementation: bind the existing local
motion owner to a commissioned GPS waypoint task, with freshly verified fix
and heading, camera coverage, bounded motion, local stopping on stale data
and actual arrival verification. Integrate rather than start another serial
controller. The tested simulation is not physical authorization. Physical
actuators remain disconnected during first integration.

No model server or Paperclip is needed for typed goals. Later a Hermes
Mission Analyst may translate natural language into the strictly validated
goal data. The deterministic loop does not depend on the 0.8B model's
instruction-following, and the eventual Hostinger migration can occur
without changing this coordinator.
