# Stationary AR4 wrist survey

**First check** — call `arm_scan_status({})` and `arm_scan_surroundings({})` in the Pi rover controller. On a fresh installation the second call lists `left`, `center`, `right` without reading the arm. The default survey order is **navigation park → left → center → right → navigation park**. The center view and park have separate purposes. No angles are shipped.

## Deployment boundary

- Use this branch's [rover_control plugin](hermes_plugin/rover_control/README.md), project modules and PL3.7.py together on the Pi. Run only one serial owner. Use the Samsung Hermes instance to request tools through that controller. Do not open the Pi serial ports from another agent. The MSI memory service and pixel detector are optional for capture.
- Set identical absolute `ROVER_PROJECT_DIR`, persistent `ROVER_RUNTIME_DIR` and `ROVER_MAPPING_RUNTIME` paths for the controller, PL and relevant local processes. Keep the runtime directory private and writable only by trusted operators. The Pi tool environment also needs OpenCV with PNG/JPEG support. RealSense SDK bindings are needed by PL and for optional 3-D deprojection. Verify the PL LEFT camera is the wrist unit by full serial. An old bridge or mismatched hold is rejected.
- Install [the survey instructions](hermes_skills/arm-survey/SKILL.md) in the active Hermes profile's skills directory under `arm-survey/SKILL.md`. Reload the plugin and instructions. Keep `ROVER_ARM_SCAN_LIVE` unset. Use the normal control token on protected calls when a lease is held. No scheduled or autonomous scans.
- Start with `arm_scan_config.example.json` copied to an untracked `arm_scan_config.json` only if no real configuration exists. Set the serial string and leave `verified` false for teaching and preview. The settling interval must be 500–10000 ms and the speed value 1–5 in firmware percentage units. Those settings do not establish physical safety.

## Teaching checklist

The operator must assess the installation, establish safeguarding, verify the physical emergency stop, isolate the tracks and auxiliary equipment and prevent other motion sources. Use a qualified operator and the manufacturer's teaching procedure. Keep people clear of the swept volume. See [OSHA robot safety guidance](https://www.osha.gov/otm/section-4-safety-hazards/chapter-4). The controller reports step counts on an open-loop installation. A matching readback cannot detect a missed step.

1. Stop mapping and any timed drive, use MANUAL, stop the auxiliary motor and wheels, and verify stationary equipment. PL expects the last wheel command to be S. Confirm there is no existing legacy arm program running. Keep the carriage fixed. Verify J1–J9 calibration and controller readiness.
2. Independently measure and verify the parked navigation pose and camera mounting transform. Use the existing `park_joints` and `park_ext_axes` in `autonomy_envelope.json`. Never substitute example geometry. Check the navigation view and unobstructed depth with the tool installed.
3. At each independently established, stationary viewing position, use `arm_scan_teach_position` with `position` and true operator confirmations for `operator_confirmed` and `base_and_aux_isolated`. This reads twice and records the reported pose. It never jogs. For replacement, explicitly include `replace`. Re-teach after changing mounting, geometry, payload or calibration. Teaching itself does not engage the execution hold.
4. Check the sweep from park through every view and back, including camera housing, gripper, links, track frame, attachments, cable slack, and surrounding obstacles. Ensure useful overlap and inspect depth quality. Keep the carriage coordinates equal to the parked values.
5. Start at park. Preview the reviewed order with `arm_scan_preview({"pattern":"quick_scan"})`. Inspect all waypoints, including the last segment. A missing view, changed carriage or failed assessment needs operator review.

The eight templates are quick, wide, panorama, floor, shelf, object, inspection and self-inspection. See `arm_scan_status` for their exact names and order. They represent viewing slots only. For a custom order, use e.g. `arm_scan_create_pattern({"pattern":"bench","positions":["left","center"]})`. Use 1–19 distinct taught names. The validator reserves the twentieth waypoint for park.

## Live commissioning boundary

Live scans need both a locally reviewed configuration marked verified and a deliberately enabled `ROVER_ARM_SCAN_LIVE=1` in the Pi controller. Any change to settings or points requires a new preview. Use a supervised, isolated installation only. This software is not a safety-rated controller.

- Provide independently measured `trajectory_geometry.json` covering installed equipment, matching defaults and a verified full scene in the runtime directory's `trajectory_scene.json`. The existing validator requires scene evidence no older than five seconds at approval and every segment. A continuously refreshed independent observation of the unchanged scene may be needed. Never refresh timestamps on stale data. The moving wrist cannot provide complete independent safety coverage. If this evidence is unavailable, stay in preview.
- A local operator reviews the exact plan with `python3 robot_trajectory.py PLAN_ID` and may grant one-time approval by adding `--approve`. Plans expire after 300 seconds. A new pose, lease, changed scene or configuration requires new review. The agent must never issue the approval.
- Only under human direction call `arm_scan_execute` with `plan_id` and both confirmations. It runs synchronously, holds the action and serial locks, checks PL's persistent hold acknowledgment, and uses the existing checked sequence executor. Captures briefly reconfigure the D435. Fixed-camera localization input is suppressed while held. No simultaneous RTAB-Map integration, platform movement, or external inference in the motion loop.
- Use `arm_scan_stop({})` from a concurrent channel in the same controller process to request a stop. A blocked tool channel cannot guarantee immediate delivery. Keep independent physical stop access. Inspect `arm_scan_status({"scan_id":"PLAN_ID"})` after interruption or restart. A stale running record is unresolved. No automatic retry, home or blind return. Preserve the hold. If recovery requires movement, the operator must first restore a known ready state. `arm_return_to_navigation_pose({})` produces a new, separately reviewed return-only plan.
- Check actual park and the restored navigation view after the run. Only then request `arm_scan_release` with the current hold's `scan_id`, `park_verified` and both confirmations. Release checks stationarity and fresh, clear depth. It does not restart anything. Re-establish mapping or localization separately and verify before driving. This branch does not add RTAB-Map database reload.

## Evidence and memory

`ROVER_RUNTIME_DIR/arm_scans` holds points, patterns, run records and per-run JPEG / aligned 16-bit depth PNG pairs. Metadata includes reported joints, flange pose, external axes, host capture time, intrinsics, camera serial, depth scale and checksums. Files persist locally. Monitor disk space, back up and manage retention manually. No images leave the controller just by scanning.

| Tool | Inputs and result |
| --- | --- |
| `robot_scan_coverage` | Pass `scan_id` to see captured and missing view names including interrupted runs. |
| `robot_scan_for_object` | Pass `scan_id` and `object`. Sends stored JPEGs to the configured `ROVER_OBJECT_PIXELS_URL`. Returns historical candidates and valid depth. Optional arm-base coordinates require matching verified hand-eye and TCP calibration. |
| `robot_scan_changes` | Pass `scan_id`, `previous_id` and `same_base_confirmed`. Reports usable depth fraction and fraction differing by more than 5 cm for identical views. Unknown depth stays unknown. |
| `robot_scan_to_memory` | Pass `scan_id`, `position` and `name`. Optionally add `location`, `note` and a verified `identity`. Queues the selected JPEG with timestamp and provenance. Identical submissions reuse an event ID. Use [memory_sync](SEMANTIC_MEMORY.md) separately for MSI delivery. |

No survey produces GPS, a map pose, a verified object identity or a motion target. Re-observe before manipulating anything. The offline checks run with `python3 -m unittest -v test_arm_scan` in the repo's normal test environment. They use simulated controllers, fabricated images and temporary state.
