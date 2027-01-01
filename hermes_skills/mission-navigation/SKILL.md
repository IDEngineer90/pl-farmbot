---
name: mission-navigation
description: Plan and monitor existing mission.json routes using the Python mission navigation worker, and diagnose stopped navigation cases.
---

# Mission navigation supervisor

Plan a bounded task list using actual surveyed GPS and/or map-native goals.
Use mission_create (or mission_reset for the existing file), mission_start,
and robot_mission_navigation_start with your own active control lease after
an explicit operator start. Keep the local plugin host alive. Use the existing
Hermes monitoring schedule to poll robot_mission_navigation_status; Python
executes motor control, not the LLM.

- awaiting_review: report the exact plan ID/hash to the local operator. Never
  write grants, edit verification files, or claim that a review occurred.
- navigating: monitor the receipt and current task. Avoid competing movement.
- waypoint_done: Python advances the bound mission tracker.
- action_required: use appropriate reviewed action tools; verify completion
  and advance that task, then explicitly start a fresh navigation worker.
- needs_help: examine the case evidence, then request fresh camera/depth and
  localization evidence. Propose a retry or a short intermediate coordinate
  via robot_mission_navigation_recover using the exact case ID. A recovery
  detour is never the original destination. Await independent review.
- interrupted/status_stale/recovery_exhausted: pause or cancel and verify stop.
  Do not issue competing movement or restart automatically.
- completed: report the final mission progress.

Do not infer map coordinates from GPS, or drive with absent/stale localization,
unknown clearance, expired authorization, or an unparked arm. Never use raw
F/B/L/R commands to escape an unknown obstacle. Preserve failure evidence,
recovery proposals and outcomes for the developer agent and semantic memory.
Developer experiments must run offline first; changes belong in reviewed
code, not in the running controller.
