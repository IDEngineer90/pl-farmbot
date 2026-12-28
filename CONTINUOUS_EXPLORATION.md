# Continuous autonomous exploration on the Pi

One operator-approved run can visit several observation points. The Pi selects the next one only after stopping and checking fresh observations. It uses the existing Phase 4 controller, RTAB-Map and PL. No model, network connection to a laptop, or per-waypoint agent call is needed by the movement loop.

Physical dispatch is **off by default**. There is no door detection, exit selection, threshold crossing, automatic home drive, arm movement or recovery drive. Exploration ends stationary at the final verified view or requests a stop at the first failed check. A stopped or interrupted run cannot resume. The existing `robot_start_exploration` workflow still provides individual leg review.

## First test with no hardware

In the repo's test environment with the existing ARrobots Python dependency, run this from the project root.

```bash
python3 -m unittest -v test_navigation_mission
```

The tests use temporary files, a simulated platform, invented sensor measurements and the real task, route, grant and ticket logic. They exercise a second frontier revealed after the first stop, a clear turn, a blind turn, sensor loss, cancellation and mismatched motion evidence. They do not run PL, open a serial port or exercise the C++ worker. The separate [native setup guide](mapping/NATIVE.md) explains its Pi build.

## Check the robot without driving

1. Install the Pi project and rover_control plugin from the same revision. Set identical project and runtime paths for PL, the mapper, the local operator console and Hermes. Follow the [native guide](mapping/NATIVE.md) and [Phase 4 commissioning procedure](README_PHASE4.md#commissioning-and-authorization). Keep live dispatch disabled during diagnostics.
2. With a stationary base and physically verified parked arm and carriage, use `robot_mapping_start({"park_confirmed":true})` for normal localization. The saved database requires a visual match. Only an explicit first survey or extension records a map. Check `robot_mapping_status` and `robot_localize` against known landmarks before relying on the pose. Extending an existing map remains an offline commissioning operation.
3. Ask Hermes to call `robot_navigation_readiness({})`. It checks configuration, controller state, lease, map, pose, battery and direction-specific depth evidence. The nested mapping report can show raw sweep states while commissioning. `F`, `L` and `R` refer to forward, left and right. Unknown, missing or stale evidence cannot clear a motion. A parked forward camera may leave the sides and rear unseen, so a real turn may remain impossible. Resolve sensor coverage physically and revalidate it. Keep the depth veto in place.
4. Review the local footprint and geofence including stopping clearance, camera transform, arm park, measured travel speed, turning rate and conservative energy costs. Use a private local exploration_energy.json with measured values. Check the physical emergency stop independently. The D435 supplies both tracking and visual odometry, so their comparison cannot rule out common errors. The arm reports step counts on an open-loop installation.

## When the map may need more coverage

In localization, a mission can visit an observation point near unknown space. Its progress then includes `mission.review_unmapped_area=true`. This is a suggestion to inspect the area. Occlusion and limited camera coverage can also create unknown cells. The Pi stays in localization. A frontier, low tracking quality or obstacle never starts a recording session. If a real extension is necessary, follow [the independent survey procedure](mapping/NATIVE.md#continue-a-saved-map-on-another-day) after stopping and closing the current session.

## Mission preview and supervision

The following is a Hermes tool call for a preview on a commissioned map. Live execution requires a separate local review. No live switches are set by the tool.

```json
{"name":"robot_plan_continuous_exploration","arguments":{"mode":"auto","range_m":1.5,"max_viewpoints":3}}
```

| Mode | Selection rule |
| --- | --- |
| frontier | Observe unknown map regions from reachable, known-free points. Finish when no eligible candidate remains. |
| patrol | Pick separated viewpoints in known free space, favoring forward travel. |
| auto | Prefer frontier observations and use patrol when no eligible frontier is found. |

The example uses the defaults. Range per leg is 0.5–5 m and the visit limit is 1–20. The local envelope also bounds duration, cumulative distance and geofence. The planner reserves a known route, distance and estimated battery energy back to the starting point. It does not guarantee return time or drive home. Home must stay reachable inside the current grid window. Coverage is measured within that window. Visit history belongs to this run.

- A live mission requires the existing commissioned Phase 4 envelope, a current control lease, a verified native RTAB-Map session, measured energy data, a stopped platform, the explicit local `allow_continuous_navigation` opt-in and enabled PL dispatch. Missing settings block live movement.
- Review the returned policy, first route, map, geofence and dynamic selection scope. `robot_execute_task` with the task plan ID and `dry_run=true` checks the task without advancing the physical survey. For actual simulated travel run the tests above.
- The independent local operator uses the Phase 4 review console with the exact plan ID and digest. This mission uses a distinct `AUTHORIZE SURVEY` confirmation. A normal single-leg grant cannot enable it. Never let an agent write grants, run this console, or edit commissioning data. Only the existing operator-confirmed `robot_execute_task` path can dispatch the reviewed mission. The grant is consumed before movement.
- Monitor `robot_get_task_progress` with the returned run ID. The mission field includes the current target, completed observations and terminal reason. Each observation records map pose, odometry displacement, accumulated leg travel and coverage. Use `robot_cancel_task` with the run ID to request a stop. Keep independent emergency stop access. A software acknowledgment does not verify physical standstill.
- Replanning stays in conservatively inflated known free space. Each moving ticket requires a newer observation captured after the previous issue, a matching camera and mapper session, parked arm, current sweep clearance, battery reserve and valid motion limits. Each arrival requires a stop acknowledgment, two subsequent observations, an updated grid and agreement between net map and odometry displacement. A fault ends the run and requires inspection and a new review.
