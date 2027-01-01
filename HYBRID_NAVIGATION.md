# RTK outdoors, RTAB-Map when GPS is unavailable

Run the UM982 and native RealSense/RTAB-Map feed simultaneously. Raw GPS remains
separate from the native map coordinates; RTAB-Map continues owning its own
localization and grid files. No automatic coordinate conversion is assumed.

## Stationary commissioning first

Complete GNSS_REINTEGRATION.md using the actual receiver test port, baud and
GNHPR message quality. Keep the drives isolated, arm/carriage physically parked,
and both controllers stationary. Check the antenna mounting offset and true-north
heading; validate fixed-RTK quality and freshness. The GPS outdoor mode also
requires a reviewed outdoor swept-volume/clearance envelope, including turning
with the parked arm and attachments, effective stopping distances, sunlight
depth coverage, and a surveyed permitted operating area. Camera sector
observations alone are not proof of the entire swept volume.

Copy gnss_navigation_config.example.json to gnss_navigation_config.json locally.
Measure the null fields; keep verification false until independently commissioned.
The existing local autonomy_envelope.json must be independently approved and
unexpired; it supplies speed/precision, duration, distance, battery reserve and
parked arm constraints. Do not substitute guessed geometry or enable verification
just to make a check pass.

Use the following switches for the eventual commissioned live mode; do NOT
enable live motion for the stationary check:

    export ROVER_GNSS=1 ROVER_RTAB_RGBD=1
    unset ROVER_GNSS_VO ROVER_FIRST_MAP_LIVE
    # only after the local safety/config review:
    export ROVER_GNSS_NAV=1 ROVER_PHASE4_LIVE=1

Retain the current RTK_PORT/RTK_BAUD and private correction credentials. Keep PL
in MANUAL and let the local executor own motion. The original GUI AUTO mode is
not the hybrid executor and must not be used for this workflow.

## Hermes navigation workflow

1. robot_get_gps_navigation_status({}) reports the preferred available source
   for a NEW route, not motion authority.
   - rtk_gps: recent RTK-fixed + independently confirmed heading quality.
   - rtabmap: GPS unusable and a fresh, verified native map and pose.
   - unavailable: neither source ready; do not move.
2. With RTK ready, robot_plan_gps_navigation takes lat/lon (WGS84). Optional
   fallback_goal has map_id, x_m, y_m, yaw_deg: only supply the independently
   surveyed same physical destination in the map, never inferred numbers.
3. Local operator reviews the actual route, fence, current camera coverage and
   plan hash using:
   
       python gps_navigation_review.py PLAN_ID PLAN_SHA256

4. robot_execute_gps_navigation requires the plan ID, operator confirmation,
   and matching control token. The local Pi executor chooses discrete F/L/R
   directions from bearing error and depth sectors, reusing the existing
   motion ticket window and stop/observe pulses. Unknown/stale depth, no RTK,
   bad heading, obstacle emergency, changed configuration, expiry, changed
   lease or stop command interrupts the run. platform_stop cancels motion
   via the epoch; the old run does not restart.
5. robot_get_gps_navigation_status({run_id: ...}) reports progress and
   handoff_required on GPS loss. Stop first. The executor checks whether a
   verified RTAB-Map pose is available and selects rtabmap if so. If the caller
   supplied a surveyed matching fallback_goal, it automatically previews the
   existing platform_goto_pose plan for the map destination. The preview still
   requires the normal local Phase-4 review and execution authorization.
   Otherwise the agent must choose a genuine map-native destination; no
   latitude/longitude is substituted as x/y. Map tracking loss leaves the
   robot stopped. An already-approved indoor route is not interrupted simply
   because a GPS signal returns.
6. For a mission starting without GPS, select RTAB-Map immediately and use
   the existing platform_goto_pose/Phase-4 process.

There is no automatic restart or autonomous movement across an unverified
outdoor/indoor coordinate boundary. Seamless continuation without a human
review is a later commissioning step requiring a surveyed GPS-to-map transform
and an independently reviewed multi-mode route. RTAB-Map must already have a
verified saved map (or be explicitly mapped and commissioned); GPS loss does
not auto-create a map. If the GNSS device is unplugged, restore the connection
and restart PL as described in GNSS_REINTEGRATION.md.

## Software tests (no motors)

    python -m unittest -v test_hybrid_navigation test_gnss_telemetry test_gnss_vo_fusion

Validate stationary source switching by interrupting GPS reception with drives
isolated and a verified native map loaded. Repeat with the map invalid to
confirm unavailable. Then commission outdoor steering, avoidance and stops
at low speed in a physically controlled area with an operator. Do not use
this software-only check as a substitute for hardware verification.
