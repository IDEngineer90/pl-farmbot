# AI-planned, Python-executed navigation missions

This is an opt-in extension to PL3.7's existing mission.json / mission_state.json
tracker. It is not the old Tk AUTO mode and is not an AI wheel-command loop.
Keep PL in MANUAL with the commissioned native RTAB-Map and UM982 hybrid
configuration from HYBRID_NAVIGATION.md. The rover_control plugin's local
Python worker sequences the existing reviewed navigation executors. The
existing motor ownership, watchdog, depth, arm park, battery, envelope,
geofence and local authorization checks are retained.

## Responsibilities

- Hermes plans a mission, obtains destinations from surveyed GIS or a known
  map, and monitors progress. The planning agent can use mission_create or
  retain the actual mission.json file. Never replace true waypoints with
  the example 0,0 coordinates or guess a GPS-to-map conversion.
- Python selects the current waypoint, previews the route, waits for the
  independent review, and executes it without AI calls for every motor pulse.
  Only the existing bounded RTK/RealSense or native map executor drives.
- The mission tracker commits a goto task only after its child run reports
  arrival and the worker obtains the action lock and sees a stopped platform.
  The mission ID, task index, task ID and owner must still match.
- When GPS is lost, the stopped worker can automatically preview the
  same destination in the verified local map, *if* map_goal was provided.
  A new map goal needs local review. Never reinterpret lat/lon as metres.
- At a non-navigation task (e.g. arm action), the worker releases its mission
  claim. The agent uses the existing reviewed action tools, verifies the
  result, completes the task and starts the navigation worker again.
- A platform stop, pause, cancel, stale child receipt, process exit or
  failed stop is not permission to resume. Use mission_pause/cancel to revoke
  the mission owner. A stale claim survives process restart deliberately;
  inspect, pause, verify stop, then explicitly resume and start a fresh worker.

## Mission task schema (illustrative placeholders, not executable coordinates)

    {"id":"outside_waypoint","type":"goto","lat":<surveyed latitude>,
     "lon":<surveyed longitude>,"radius_m":0.5,
     "map_goal":{"map_id":"surveyed_map","x_m":<surveyed x>,
                 "y_m":<surveyed y>,"yaw_deg":<surveyed yaw>}}

A map-only goto may omit lat/lon. A GPS-only goto may omit map_goal, but
then GPS loss cannot continue to that destination in RTAB-Map. An explicit
map_goal means the same physical destination if GPS coordinates are also
specified. The GPS commissioned arrival radius may not exceed the mission
radius; the metric controller uses a supported tolerance no larger than
the mission radius. The example mission.json in Git is unchanged.

## Hermes workflow

1. Acquire the existing control lease; park arm/carriage and verify battery,
   depth, GNSS/map tracking and stationary state.
2. Use mission_create with the approved task list or mission_reset to reload
   the real mission.json, then mission_start (or mission_resume when paused).
3. Call robot_mission_navigation_start with control_token and
   operator_confirmed=true only after the operator requests this run. Keep
   the local Hermes process alive for the worker; no automatic restart.
4. Poll robot_mission_navigation_status with the returned run_id, e.g. from
   the existing Hermes navigation/operator monitoring loop every 2–5 s.
   The model need not be on the motor-control critical path.
5. For awaiting_review, inspect the preview and exact SHA in status.
   A local human reviews each route using the existing independent commands:
      - GPS: python gps_navigation_review.py PLAN_ID PLAN_SHA256
      - map: python autonomy_envelope.py PLAN_ID PLAN_SHA256
   After an exact grant appears the worker automatically dispatches the leg
   using the existing executors. A review expires after five minutes; a
   reviewed leg still rechecks the live guards at dispatch.
6. Poll status for navigating, waypoint_done, completed, action_required or
   needs_help. On status_stale / interrupted / recovery_exhausted, pause or
   cancel and verify stop; do not infer completion or issue further movement.

This intentionally retains the current per-leg independent local review.
It restores independent Python navigation and auto-advancement, not yet a
single unattended approval for a complete mixed-frame mission. Future work:
commission a mission-wide bounded route envelope, map/GPS survey transform,
and independently reviewed dynamic route policy before removing per-leg
review. Do not set verification flags to bypass this phase.

## Stuck/corner cases and AI recovery

The existing GPS controller avoids obstacles using depth-guided F/L/R
commands and re-aligns to the target; a new 20 s / 0.20 m net progress
watch also stops GPS attempts that fail to make meaningful progress. This
is a lack-of-progress heuristic, not an encoder-based stall detector.
RTAB-Map retains its existing trajectory/clearance checks and slip/stall
detector. A blocked, failed, unknown or ambiguous leg stays in_progress.

When needs_help appears:
1. Inspect the recorded source, GPS, depth, map pose, platform status and
   previous child receipt. Ask the vision agent for fresh images and scene
   interpretation; obtain further evidence as necessary.
2. Decide whether to pause, retry the original goal, or propose one nearby
   *observed and localization-valid* intermediate waypoint.
3. Use robot_mission_navigation_recover with run_id, matching case_id, own
   control_token and a reason describing evidence/strategy. Omit detour for
   a retry. A detour is either {lat,lon} for RTK or
   {map_id,x_m,y_m,yaw_deg} for map navigation, within 1 m of the measured
   start at preview, not a raw reverse or blind turn.
4. The worker previews the recovery route and waits for a new independent
   local review. Successful detour arrival is **not** task completion; the
   original destination is replanned. Limit: two recovery proposals per
   task per supervisor run. No automatic retries after exhaustion.
5. If no trustworthy localization or clearance is available, remain stopped.
   A vision description alone cannot authorize a motor movement.

## Continuous development

Mission run receipts live in .robot_runtime/mission_navigation_runs
(or the configured ROVER_RUNTIME_DIR) and include bounded state events,
stuck case evidence, agent recovery proposals and current child results.
They contain no control token. Preserve these records with existing
robot_development robot_learn_from_failure / robot_record_lesson /
robot_record_success and the memory/training pipeline. Agent descriptions
remain hypotheses until verified against fresh observations.

Developer workflow: reproduce on hardware-free tests, build a candidate
deterministic recovery policy, compare outcomes with the baseline on recorded
cases, submit a reviewed PR, test physically under local supervision, then
deploy intentionally. Never let a live navigation worker edit its own code,
grant files, verification flags or firmware.

## Hardware-free verification

    python -m unittest -v test_supervised_mission_navigation test_hybrid_navigation

This tests mission ownership, conditional task advancement, pause/restart,
frame selection, recovery limits, detour vs original destination, review/stop
ordering, GPS ticket guards and simulated handoff. It is not a physical
navigation test.
