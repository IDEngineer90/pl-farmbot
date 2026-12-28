---
name: arm-survey
description: Preview or supervise a taught AR4 wrist-camera survey on a stationary rover, check captured views, and selectively queue observations for memory.
---

# AR4 wrist survey

Use the single Pi controller that owns the Teensy and PL bridge. Keep the Samsung agent in a supervisory role. Never use a second serial client. Use the existing operator lease when required. A plan ID is also the scan ID.

## When someone asks to look around

1. Call `arm_scan_status({})`. If there is a hold or a running record without an active controller, report it and stop for operator recovery.
2. Call `arm_scan_surroundings({"pattern":"quick_scan"})` for a preview. Show missing names in order. Ask the operator to verify park, each view, cable clearance and the complete paths between them and back. Never invent angles or jog the arm to fill gaps.
3. When explicitly asked to record an already stationary pose, use `arm_scan_teach_position` with the operator-supplied name only after the operator has confirmed physical isolation and the view. A saved point does not approve any movement. To group taught names use `arm_scan_create_pattern`.
4. Show the full `arm_scan_preview` result including the final park segment, validation status and plan ID. End here by default. Report missing geometry or scene evidence. Never create an approval, alter a configuration, supply false confirmations, or use generic joint moves to bypass a refusal.

## Supervised execution only

- Never start from idle, a schedule, a reminder or a general request to explore. Require an explicit request for this exact approved plan, a present operator with physical stop control, a secured work area, isolated tracks and auxiliary motor, fixed carriage, stopped mapping and verified camera. Defer to the operator for all commissioning. Do not change the live switch.
- Use `arm_scan_execute` only once per reviewed plan. Do not send parallel motion or model requests. The call is synchronous. Monitor from the same controller using `arm_scan_status`. A user stop takes priority. Call `arm_scan_stop({})` immediately when requested. Never represent a software stop as physical verification.
- On failure, timeout, disconnection, or a partial scan, report the last recorded view and hold. Do not retry, home, release the hold, or return automatically. A return-only preview is available through `arm_return_to_navigation_pose` after operator recovery. It needs its own review and approval.
- On success, request independent physical park verification. Only release a matching hold with `arm_scan_release` on explicit operator instruction. Do not start driving, restart mapping or assume localization is valid.

## Review

Use `robot_scan_coverage` for recorded views. This does not measure area coverage. Use `robot_scan_for_object` for historical candidates and `robot_scan_changes` only when the operator verifies identical base placement. Preserve uncertainty. Use `robot_scan_to_memory` for a selected view with a meaningful label. Reuse an identity only when verified. Report queued versus synced. Use `memory_sync` separately. Never infer a world position, grasp target or permission to move from a stored image.
