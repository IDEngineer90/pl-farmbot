# Unified RTK waypoint missions (commissioning implementation)

## Architecture

GoalCoordinator → existing MissionTracker (one mission ID, one current index)
→ PL's local RTK controller → the existing Arduino serial owner.

GNSS only reports sensor observations. The old GNSS mission list and
progress.json index are no longer read or written for navigation.
The PL Tk AUTO button is now a local, route-specific authorization step,
not a legacy direct-driving mode. The existing local-map Phase 4 executor
remains separate; do not enable both physical motion modes.

The tracker atomically checkpoints the mission before advancing, validates
task shape, refuses replacement of running/paused missions, and pauses
interrupted running missions on controller startup. Existing action tasks
remain in the same sequence: RTK stops at an action and does not skip it.
GPS completion is accepted only from the local controller (not the generic
mission_complete_task tool). Multiple waypoints in one contiguous GPS
segment are handled automatically.

## What is protected and what is not yet commissioned

- RTK FIXED (GGA quality 4), fresh checksummed position and dual-antenna
  heading; no course-over-ground/vision-only fallback on stale GPS.
- The specific valid GNHPR quality values, heading offset and steering sign
  must be measured on this receiver and installation. The code retains
  the repository's documented GNHPR field layout; bench verification
  against the actual UM982 stream is required.
- Duplicate receiver epochs cannot extend freshness or count as arrivals.
- Fresh depth with valid measurements in all sectors; unknown depth stops.
- Battery reserve, verified watchdog response, low-speed precision mode,
  mutually exclusive local motion ownership, fixed/secure camera and arm,
  physically isolated auxiliary drive, reviewed circular working area and
  finite travel/time limits.
- Commands go through the original serial connection with an independent
  0.30-second renewal watchdog. Failed stop writes inhibit heartbeats and
  future motion commands; the independent Arduino watchdog is the fallback.
  This implementation does not establish that the serial acknowledgment
  represents measured physical stopping. Commission the hardware watchdog,
  emergency stop, and actual stopping distance before power-on testing.
- Arrival stops first, waits at least 0.5 s for settling, then checks three
  distinct fresh fixes, positional consistency, and requested radius minus
  the reviewed error allowance. It records commanded stationary evidence,
  not independent wheel-speed measurement.
- Stale, obstructed or unknown perception, RTK degradation, loss of heading,
  suspected stall/jump, timeout, operator stop, or interruption pauses the
  mission. No automatic resumption after a HOLD. With the optional detour
  controller enabled, an ordinary obstacle inside the reviewed test area
  can first trigger a stop-and-plan sequence; details in [RTK_DETOURS.md](RTK_DETOURS.md).
  Emergency stops, unobserved/unsafe routes and lost evidence still pause
  and require local review. Default detour mode is disabled.
- Turning is disabled unless separately commissioned. A front/wrist camera
  does not by itself prove complete swept-volume clearance; leave turning
  disabled until the swept area and the sensing geometry are verified.
- Precision mode is not a closed-loop speed measurement; the hardware must
  be measured and reviewed. The provided config is deliberately incomplete,
  with commissioning off, no actual coordinates or live settings.

## Tests today (no Arduino or motors)

On your isolated checkout:

```bash
cd ~/Downloads/autonomy-v1
git pull --ff-only
python3 -m unittest discover -s tests -p 'test_rtk_mission.py' -v
python3 -m unittest discover -s tests -p 'test_goal_coordinator.py' -v
python3 -m unittest discover -s tests -p 'test_rtk_pl_wiring.py' -v
python3 -m unittest discover -s tests -p 'test_rtk_detours.py' -v
```

These test simulated sensor observations, the pure decision logic, tracker
persistence/identity, the coordinator handoff, and mocked command timers.
They do not start PL, open serial ports or establish physical stopping
distances. The full existing PL process still expects the base Arduino and
RealSense to be connected; do not launch it on an incomplete hardware setup.

## Real stationary sensor bench (base Arduino not required)

With actuators disconnected, stop any other processes using the GNSS serial
port or selected RealSense. Run from the checkout using the Pi's existing
sensor-compatible Python and GNSS/NTRIP environment:

```bash
python3 rtk_bench.py --duration 60 --camera
```

This reuses the GNSS reader and depth clearance function without importing
PL or opening any Arduino/Teensy connection. Use `--camera-serial SERIAL`
when more than one camera is attached, or omit `--camera` if unavailable.
Actual receiver quality codes, raw fix ages, and depth coverage are reported.
The sensor bench cannot establish motion clearance or authorize movement.

## Integration after bench verification

Review the diff in draft PR #21. Before copying changes to the Pi's working
PL project, back up local code and mission_state.json. Preserve the correct
Python 3.11 environment for RealSense and existing GNSS/NTRIP configuration.

Start with drives isolated. Verify real GNSS epochs, fix quality, heading
quality/offset, timestamp cadence and camera clearance. Verify base
controller identity, firmware watchdog, e-stop, battery monitor, fixed
camera/park and isolated auxiliary drive, physical precision speed and
stopping distance. A local supervisor must review the test area and route.
Only then create the actual ignored local commissioning file from
rtk_mission_config.example.json with measured values. Do not commit
commissioning coordinates or credentials. No live configuration is supplied.

The existing PL controller accepts `ROVER_GNSS_VO=1` to open GNSS and
`ROVER_RTK_MISSION_LIVE=1` to select this locally authorized mode. Leave
live mode unset for software tests. Do not combine it with
ROVER_RTAB_RGBD, ROVER_PHASE4_LIVE or ROVER_FIRST_MAP_LIVE physical modes.
The dedicated RTK mode disables local arm program launches and auxiliary
drive commands. It requires the existing action lock and no outstanding
agent control lease at local authorization.

Once PL is running and the hardware has been commissioned, the goal
coordinator can prepare a route using reviewed actual coordinates:

```bash
python3 goal_coordinator.py --mode observe submit waypoints --params "$REVIEWED_WAYPOINT_JSON"
python3 goal_coordinator.py --mode observe serve --interval 2
```

The objective first checks raw GNSS observations and then waits in
`awaiting_rtk`. In another terminal, using the same runtime/database:

```bash
python3 goal_coordinator.py --mode observe stage-rtk GOAL_ID
```

This stages the exact MissionTracker task list with the shared cooperative
lock and no active lease. It does not physically start anything. If a
mission was already staged using the existing authorized mission_create
tool, use `attach-rtk GOAL_ID` instead. An existing running/paused mission
cannot be overwritten; cancel or finish it first. After explicit local
review and readiness checks, the PL AUTO button may start the contiguous
waypoint segment. The worker follows the tracker and marks completion only
when matching verified arrival evidence exists for **every** submitted
waypoint. If anything fails, monitor the paused tracker and review the
reason; do not script automatic retries of physical motion.

The following existing bridge requests are useful for stationary monitoring:

```bash
curl -s http://127.0.0.1:8765/health
curl -s http://127.0.0.1:8765/command -H 'Content-Type: application/json' -d '{"cmd":"get_gps"}'
curl -s http://127.0.0.1:8765/command -H 'Content-Type: application/json' -d '{"cmd":"rtk_mission_status"}'
```

A stop or pause is always local and does not need the AI model or Paperclip.
No hardware is deployed by the branch itself.

## Agent-managed mission lifecycle

The existing mission tools now support scoped GPS plan save, locally reviewed agent activation, pause/resume, cancellation and deletion. Gemma remains the Paperclip coordinator; the Pi's Mission Analyst and Robot Operator use the tools. See [OUTDOOR_MISSION_DAY1.md](OUTDOOR_MISSION_DAY1.md) for the exact workflow and test task.
