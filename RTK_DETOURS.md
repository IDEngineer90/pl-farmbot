# Automatic local RTK obstacle detours

This is an extension of the existing PL RTK waypoint executor, not another
motor owner, another GPS mission list, or an AI-dependent steering loop.
Detours are OFF in the supplied example commissioning file.

## Behavior

1. GNSS supplies a fresh RTK FIXED pose and dual-antenna heading.
   The existing depth feed supplies the current frame, matching intrinsics,
   depth scale and sector measurements.
2. A calibrated camera-to-base transform projects obstacle returns in 3D
   into the reviewed local east/north survey. Newly occupied cells stay
   occupied for the lifetime of the authorized run. Invalid depth does not
   mark anything free. Unknown cells and map edges remain blocked.
3. When the ordinary route is blocked, the controller first commands S.
   It waits at least 0.5 seconds before calculating a new A* path.
   The shared grid planner inflates occupied and unknown cells by the
   full rotating vehicle radius plus pose, projection, stopping and
   grid-cell allowances. It selects either side based on real map evidence.
4. The controller follows internal temporary goals with RTK feedback.
   Every forward command still needs the original fresh clear depth sectors
   and a free predicted short forward corridor. Turns are restricted to
   the reviewed turn-sweep area and current inflated map. An obstructed
   detour corridor causes another stop/replan, subject to limits.
5. As soon as the original route is clear on the conservative map and
   live depth, the controller rejoins it. Only the **original** GPS target
   can complete the mission task, with three distinct post-stop RTK fixes.
   The underlying MissionTracker ID, task order and arrival logic are unchanged.
6. An emergency latch, missing/unknown/stale perception, insufficient
   footprint coverage, no route, excessive pose/depth timing uncertainty,
   RTK degradation, stall, geofence, attempt, travel or time limit stops
   and pauses. There is no automatic restart from HOLD or reverse escape.

The existing bridge get_status and rtk_mission_status expose the detour
phase, current temporary target, remaining local waypoints, added obstacle
cells, run attempt count, planned route length and number of rejoins.
Agent-facing status also includes original target, observed depth zones,
run identity, event sequence and bounded recent navigation events.
Optional agent-assisted replanning and asynchronous notification are described
in [RTK_AGENT_ASSIST.md](RTK_AGENT_ASSIST.md). No direct motor command or
new motion authorization is granted by the assist tool.

## First open-field commissioning prerequisites

The current first version is for a **controlled, inspected outdoor test
area**, on reasonably level surveyed terrain, with one fixed forward
RealSense and the full arm/attachments parked and secured. A single camera
on the wrist cannot see the rear and both sides of the robot simultaneously.
The static survey and a local turn-sweep review are essential; this is not
certification for unrestricted operation around moving people, vehicles,
drop-offs, vegetation or narrow spaces. Do not rely on the map to detect
objects that enter an unobserved area. Additional surround sensing or a
validated arm-scan and pose/coverage system is needed for those cases.

Use the existing RTK mission local commissioning requirements as well.
Before enabling the optional detour, provide measured:

- A **verified, recent occupancy survey** whose grid covers the robot,
  all intended GPS waypoints and sufficient space around the alternate route.
  Survey anchor must be the same GNSS origin as the RTK config. Occupancy
  values: -1 unknown, 0 known free, 1 occupied. Do not fill unknown
  cells with free values just to make a path pass.
- Full rotating footprint radius including all carriage, tracks, parked
  arm and attachments, plus full occupied robot height; actual base
  rotation reference relative to the GNSS antenna. The RTK base-reference
  error must be included in the reviewed position error.
- Measured optical-to-base rotation R_body_camera (3x3 right-handed rotation)
  and translation t_body_camera_m (3-vector), with x forward, y left,
  z up from the reviewed floor elevation. Confirm parked camera pose,
  device serial, floor tolerance, depth intrinsics and projection model.
- Conservative static_projection_error_m including survey alignment,
  calibration and distortion error; projection_error_m is the larger
  combined allowance including the worst allowed timing error.
  The code also uses measured max_turn_rate_deg_s and measured drive
  speed to reject frame/pose synchronization errors that exceed the
  allowance. The stationary sensor test reports actual data cadence.
- Review turning space, controlled area, obstacle exclusion, base precision
  speed, battery, watchdog, independent emergency stop, distance/time
  limits and maximum detour attempts. Begin from a stopped,
  freshly clear position. Locally commission using measured values only.

The template has an empty survey, null measurements and all approvals off.
Do not copy synthetic unit-test geometry, map or GPS coordinates into the
physical controller.

## Use the existing mapping system to prepare the survey

If an existing verified local map is available (for example from the
RTAB-Map mapping workflow), use its exported occupancy grid JSON
with at least three corresponding measured map/RTK points:
two at least 2 metres apart and one independently measured at least
1 metre off the baseline. The alignment file format is:

- gnss_origin: [latitude, longitude], exactly the same as the RTK policy.
- anchors: array of records with map_xy_m: [x, y] and
  rtk_lat_lon: [latitude, longitude].

From the checkout, using actual measured input files:

```bash
python3 rtk_detour_survey.py --map REVIEWED_MAP.json --alignment MEASURED_ALIGNMENT.json > rtk_survey.json
```

The converter checks metric scale and independent alignment residual
(max 10 cm), preserves unknowns and conservatively resamples overlapping
cells. It does not acquire or certify the survey, check floor hazards,
or grant motion authorization. Review the resulting grid in the surveyed
test area, then insert the output JSON object as the detour.survey member
of the local ignored rtk_mission_config.json. Source timestamp is retained;
the local survey review must be after its acquisition and within 24 hours.
The map mode and physical RTK mode remain mutually exclusive; the survey
is imported offline and no second motor owner is started.

## Tests with the currently connected hardware

```bash
python3 -m unittest discover -s tests -p 'test_rtk_detours.py' -v
python3 -m unittest discover -s tests -p 'test_rtk_pl_wiring.py' -v
python3 rtk_bench.py --duration 60 --camera
```

The stationary bench requires neither Arduino nor arm. Stop other GNSS and
camera owners first. It prints camera serial, intrinsics and GNSS quality.
If a local measured camera configuration is available, also use
`--detour-geometry LOCAL_GEOMETRY.json` to inspect projected obstacle counts,
bounds and processing time without opening the motor ports. A geometry
file can be the detour object or the entire local RTK config with a detour
object. Projection preview does not authorize or certify motion.

Tests include alternate-side selection, a complete simulated trajectory
around a new obstacle and rejoining the original target, no path in unknown
space, new obstacles on a planned route, lost clearance, timing errors,
distance budgets, camera identity, alignment and the actual PL stop/turn/stop
dispatch sequence using a fake serial controller. No real motor movement,
camera calibration, survey or sensor performance has been verified here.

## Subsequent hardware tests

After stationary GNSS/depth checks, review the PR and complete the full RTK
commissioning. Start with one ordinary waypoint and one fixed visible
obstacle inside an unobstructed controlled field, with drives verified and
an independent physical stop. Compare planned vs measured trajectory and
check that the original waypoint, rather than an intermediate detour
point, records the only arrival. Then repeat with the other side blocked,
both routes blocked, sensor interruption and fresh obstacle on the detour.
Keep the initial low-speed and finite budget settings reviewed locally.

The next extension for tight environments is not an AI override of these
checks: it is validated arm-assisted scanning or other wider sensing,
calibrated pose transforms, fresh coverage of the actual swept volume,
and collision-aware base/arm coordination.
