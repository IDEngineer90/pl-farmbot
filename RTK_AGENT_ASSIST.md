# RTK early avoidance and Hermes involvement

The camera and Python controller own obstacle reaction. Calibrated depth
returns up to 6 m can mark new occupied cells on the reviewed survey;
an obstruction in the original corridor can trigger a detour before the
normal sector clearance veto (for example at 2.8 m). The actual detection
range depends on sunlight, depth quality, camera geometry and terrain.
The operator must measure speed and stopping reserve; the emergency latch
and short-pulse watchdog are unchanged. The 2–3 m look-ahead is not a
guaranteed outdoor camera range or a guarantee of sufficient stopping room.

The controller does not wait for the model. It commands stop, settles, plans,
turns and follows the validated path. It publishes concise navigation events
through the existing platform_get_status tool and rtk_mission_status bridge:
detour_stop_and_plan, detour_plan_ready, detour_rejoined, hold,
stop_unconfirmed, waypoint_committed and segment_finished. Recent events
include depth sector distances, the temporary target, route length, plan
attempts and reason. Each run has a distinct ID, and events have sequence
numbers. A temporary target never completes the original mission.

## Update existing Hermes profiles (no new agents or keys)

On the Pi, from this checkout, while profile sessions are idle:

```bash
python3 install_rtk_agent_assist.py
python3 install_rtk_agent_assist.py --apply
for role in navigation robot-operator mission-analyst; do
  hermes -p "$role" prompt-size --json
done
```

The first command previews changes. The second backs up the existing
installed rover_control tools and manages the known robot-role-tools
allowlists, manifests and SOUL.md guidance. It adds no direct drive
or arm tool. The two operating roles receive the existing platform_stop
and the one missing rtk_detour_assist tool; Mission Analyst receives
the existing compact platform_get_status tool for evidence. The updated installer also adds scoped physical start/pause/resume permissions to Robot Operator and GPS plan saving, cancellation/deletion to Mission Analyst; see [OUTDOOR_MISSION_DAY1.md](OUTDOOR_MISSION_DAY1.md). No model
routing, API keys, gateway configuration or physical commissioning settings
are modified. Newly started CLI/API sessions must load the updated
registration; restart existing idle gateway workers using the installation's
normal procedure if necessary. Check each profile's registration.json:
expected and registered must match and missing/errors must be empty.
The original repair script verifies the earlier observation-only allowlists
and should not be rerun over these intentional changes.

## Event-driven agent wakeup

After PL is running, a separate read-only watcher may be started:

```bash
python3 rtk_agent_watch.py
```

To send events to the existing Navigation agent using its current local
Hermes profile and model:

```bash
python3 rtk_agent_watch.py --notify-hermes
```

The watcher polls the existing local bridge, deduplicates by run and event
sequence within the process, prints compact events and coalesces while
one model invocation is running. It launches at most one local Hermes CLI
chat at once, with a 180-second timeout. It wakes Navigation on detour
start, plan, rejoin, hold or unconfirmed stop. It reads no credentials.
This is an independent local CLI session, not a Paperclip task/chat and not
a direct message delivery to other agents; Robot Operator and Mission
Analyst can read the same event history with their status tool. The watcher
is opt-in and no service or cron job is installed. Run one watcher only.
Preview-only mode can also use --once. A failed read is unknown, never ready.
No AI response is needed for real-time motion, emergency stops or detours.

## Bounded AI intervention

Only in a fully commissioned locally approved RTK run, where the local
detour.allow_agent_assist setting has explicitly been enabled, can the
operating agents request a replan. The existing status exposes
detour.agent_assist_available. They call rtk_detour_assist with the exact
mission_id, run_id, current_index, event_seq from fresh status and
preferred_side (auto, left or right). Side bias is relative to the
current-to-goal line in ENU, not a motor command. A* uses cost bias only;
free-space inflation and every path constraint are unchanged. The planner
may choose the other side or revert to auto if the requested side cannot
fit distance limits. The bridge commands S before accepting, then the
normal controller waits for settling and replans with fresh measurements.
Request acceptance is not proof of movement.

A stale request, different mission or run, disabled assist, inactive detour,
unavailable interlock or exhausted attempt budget cannot grant motion.
The runtime's normal distance, time, footprint, survey, depth, position,
turn-sweep and emergency guards apply. An agent cannot restart HOLD or
force passage into unknown space. It can use platform_stop, report the
actual hold reason, and propose inspection or a fresh reviewed route.
Navigation supports assisted replanning while an active detour is already
valid; unrecoverable blocked/unsafe conditions still halt locally. This
does not grant free-form AI steering, arm scanning or live hardware
authorization. Those need separate commissioned capabilities.

## Tests

```bash
python3 -m unittest discover -s tests -p 'test_rtk_agent_assist.py' -v
python3 -m unittest discover -s tests -p 'test_rtk_detours.py' -v
python3 -m unittest discover -s tests -p 'test_rtk_pl_wiring.py' -v
```

The simulated 2.8 m obstacle triggers stop-and-plan even with the normal
2.5 m camera sector threshold. Tests also cover agent-initiated stop/replan,
replay rejection, emergency latch after assist, event deduplication,
exact bridge arguments and backed-up/idempotent profile installer.
No live Pi, motor, camera, Hermes gateway or AI notification delivery
has been tested from this workspace.
