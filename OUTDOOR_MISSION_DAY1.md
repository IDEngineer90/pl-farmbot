# January 2 — outdoor waypoint mission with Paperclip Gamma

## Architecture

Gamma is the **Paperclip coordinator**, not a Hermes profile or a process on
the Pi. She delegates through the already configured authenticated Hermes
gateway to the existing Pi agents. Mission Analyst owns planning, saving, administrative cancellation and deletion; Robot Operator owns physical start, pause and resume. Navigation and
Vision monitor localization and obstacles. Systems Engineer checks hardware,
power and services. PL/Python, not any language model, owns the real-time
GNSS, camera, movement, arrival, detour and emergency-stop loop.

## Mission lifecycle

- **Plan:** Mission Analyst converts the user-supplied 1–20 actual ordered
  GPS latitude/longitude pairs and reviewed arrival radii to exact goto tasks.
  It does not invent GPS points or authorize physical movement.
- **Save:** Read mission_get_progress. Use mission_create with tasks and the
  exact expected_mission_id (null if the active mission was deleted). Each
  task contains only id, type=goto, lat, lon, radius_m. A pending, running
  or paused nonempty mission will not be replaced by the scoped agent save.
  The authoritative mission state is saved atomically; no second waypoint
  queue is required. Report the actual returned mission_id.
- **Activate:** On the Pi, after full RTK commissioning, explicitly enable
  allow_agent_activation in the ignored local RTK commissioning config.
  The local operator reviews the exact current route with the new
  "Authorize agent START / RESUME" Tk button. It creates a single-use
  in-memory grant for the exact mission state and exact reviewed config,
  valid for at most five minutes and no longer than the commissioning.
  The grant permits no movement by itself.
  Robot Operator reads platform_get_status and mission_get_progress, then
  requests mission_start with the exact mission_id. Only the actual PL
  controller can consume the grant, recheck readiness, obtain the existing
  action lock and start the RTK executor. If rejected, report the reason;
  do not automatically retry. Local manual AUTO review remains available.
- **Stop:** mission_pause(mission_id) sends a stop command through the
  existing PL controller, pauses and keeps completed task evidence. Use
  independent physical emergency stop when appropriate. Check stop_failed
  and actual status; serial acknowledgment is not measured standstill.
- **Resume:** Fresh local route review and an explicit one-use RESUME grant
  are required. Robot Operator calls mission_resume(mission_id) and the
  controller resumes at the saved unfinished waypoint, not the beginning.
  New run time/travel budgets are reviewed locally. A fault HOLD must be
  investigated first. No automatic replay after reboot or a stop.
- **Cancel:** Robot Operator pauses and confirms stopped. Mission Analyst
  calls mission_cancel(mission_id) to administratively end the mission and
  preserve the record; it cannot be resumed. The analyst cannot issue
  physical stop commands through scoped cancellation.
- **Delete:** On an explicit user deletion request, Robot Operator confirms
  stopped, then Mission Analyst calls mission_delete with exact mission_id and
  confirm_delete=true. The active saved plan, task progress and RTK status
  are cleared, the checkpoint is persisted empty with mission_id=null,
  and it cannot reappear on restart. A stale mission ID is rejected.
  This is not bulk deletion of the unrelated legacy mission.json template,
  Paperclip issues, backups, audit logs or optional coordinator goal history.
  An attached coordinator goal observing deletion becomes cancelled, not
  automatically restaged. A new mission gets a new ID.

In dedicated RTK mode mission_start/resume without the reviewed identity
and grant cannot change the logical tracker to running. Agent calls do
not gain direct drive or arm control. One physical controller owns motion.

## Setup and bench

Review draft PR #21 in a clean checkout. Back up working PL code/state before
integrating with local changes. Run the focused tests and stationary bench
using the existing sensor Python. See RTK_MISSION.md and RTK_DETOURS.md.

```bash
python3 -m unittest discover -s tests -p 'test_rtk_mission.py' -v
python3 -m unittest discover -s tests -p 'test_rtk_pl_wiring.py' -v
python3 -m unittest discover -s tests -p 'test_rtk_detours.py' -v
python3 -m unittest discover -s tests -p 'test_rtk_agent_assist.py' -v
python3 -m unittest discover -s tests -p 'test_goal_coordinator.py' -v
python3 rtk_bench.py --duration 60 --camera
```

The bench needs only GNSS and RealSense, not Arduino or the arm. Stop competing
sensor owners before the bench. Do not launch full PL before reconnecting and
checking the base Arduino and drive hardware.

Install the updated role permissions, using the same backup-first script
as the agent detour extension. This touches only the existing local
rover_control handlers/schemas and managed role allowlists/manifests/souls:

```bash
python3 install_rtk_agent_assist.py
python3 install_rtk_agent_assist.py --apply
for role in robot-operator mission-analyst navigation; do
  hermes -p "$role" prompt-size --json
done
```

Reload idle Hermes gateway workers via the existing procedure if needed.
Check expected and registered tool lists, missing/errors, then make
authenticated read-only calls from Paperclip Gamma. No gateway key, model
endpoint or Paperclip secret changes; no new Gamma profile on the Pi.
The direct saved-mission workflow does not require the optional goal
coordinator daemon or its extra goal tools.

## First physical test

Only after supervised commissioning: base Arduino/drives, battery and
watchdog, independent emergency stop, parked arm/camera, isolated auxiliary,
actual slow speed and stopping distance, RTK FIXED and verified dual-antenna
heading, fresh adequate depth, inspected clear work area and exact GPS targets.

1. Save one short GPS waypoint and review it.
2. Grant START locally and ask Gamma to have Robot Operator activate it.
3. Verify arrival via three distinct fresh RTK FIXED observations after stop.
4. Save a 3-point route in the same reviewed area. Start, stop between
   points, verify progress retained, grant RESUME locally, continue.
5. After the basic route passes, test detours if the surveyed map, camera
   transform and turning sweep have been commissioned. RealSense detection
   at 2–3 m is not guaranteed outdoors; use measured depth evidence.
6. Verify delete on a stopped mission, then verify a new mission can be saved.

For optional event notifications, after PL runs:
```bash
python3 rtk_agent_watch.py --notify-hermes
```
This wakes the Pi's Navigation profile through its local CLI; it does NOT
wake Paperclip Gamma directly. Gamma obtains status via the existing
gateway agents. Python does not wait on agents, the Samsung 0.8B model,
or the future GPU host.

## Copy into Paperclip Gamma

Title: Outdoor RTK waypoint navigation and mission lifecycle.

Objective: Have the robot visit the supplied real GPS points in order,
using the existing PL Python controller. Delegate preparation and saving
to Mission Analyst, execution coordination to Robot Operator, readiness
to Systems Engineer, and monitoring to Navigation and Vision.
Do not invent tools or coordinates; ask me for missing GPS points or
measurements. Use the scoped mission ID for all lifecycle operations.

Before physical motion, report actual GNSS fix/heading, depth, power,
watchdog, controller readiness, validated route and local authorization
status. Save the plan, report its mission ID, then wait for my local
START authorization. Request mission_start through Robot Operator.
Monitor original waypoint completion and automatic detours. Upon stop
request use mission_pause, retain progress, and verify stopped status.
Upon resume request wait for a fresh local RESUME grant and continue
the same unfinished waypoint. On my explicit cancel or delete request,
delegate physical stop to Robot Operator and administrative cancellation
or deletion to Mission Analyst. Deletion must clear the stopped mission,
not recreate it.
Never retry movement automatically after HOLD, change coordinates,
override a safety guard or claim a waypoint reached without evidence.

Report requested vs verified coordinates, distance error, distinct RTK
fix count, timestamps, progress count, detour/rejoin/hold events and
any incomplete steps. Stop if the local controller refuses or evidence
is missing. First test a single point; then test three points after
approval. Keep the arm and auxiliary drive out of this test.

## Verified versus pending

74 focused unit/integration tests pass using synthetic GNSS/depth and a
mocked Arduino; included are early obstacle detours, bounded AI assistance,
exact mission save, single-use activation, pause/resume without losing
progress, stale identity/config veto and persistent deletion.
No live Pi deployment, Paperclip gateway notification, hardware movement,
actual outdoor GNSS/depth accuracy, survey or stop performance was verified
here. The PR remains draft and the example physical settings are disabled.

## Local manual takeover (must verify before moving)

See MANUAL_OVERRIDE.md. Local STOP buttons, X or Escape override AI control.
A direction input during autonomy stops and transfers ownership first; jog
again after confirming the base is stopped. Check local_manual_override in
platform_get_status. Gamma must not request movement while it is true.
A local release and a fresh route grant are required before RTK resumes.
The independent physical emergency stop and actual hardware test are still
mandatory. Hybrid scene/quality selection is described in
LOCALIZATION_SWITCH.md; live cross-source handoff is not part of Day 1.

For local recovery when the camera blocks a human retreat, use the local
**DIRECT MANUAL RECOVERY (no camera veto)** button, with the actual Precision
slow-speed setting physically verified. This is not a Paperclip command.
Only short locally initiated jogs are allowed; all autonomous depth guards and
independent fault/stop checks remain. Change back to assisted manual or stop
and explicitly release local ownership after a working camera is available.
