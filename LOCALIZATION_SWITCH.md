# Hybrid localization: GNSS quality + visual environment

The two signals are independent. The existing Pi controller owns GNSS and
RealSense acquisition; the Vision Agent provides a semantic observation, not
a motor command. Gamma (Paperclip, off the Pi) can request a Vision assessment
and send actual evidence to Navigation. No new inference model or agent needed.

## Decision policy (implemented, hardware-free)

| Camera scene | RTK quality | Map/goal readiness | Recommendation |
|---|---|---|---|
| Outdoor | Fresh calibrated RTK FIXED + dual-antenna heading | GPS goal | RTK |
| Indoor | Any, even apparently good RTK | Fresh verified RTAB pose + same-map goal | RTAB-Map |
| Outdoor | GNSS degraded | Fresh verified RTAB pose + same-map goal | RTAB-Map |
| Doorway, transition, unknown or stale image | Any | Any | HOLD to assess a stopped transition |
| Any | No compatible valid source | Not ready | HOLD |

`localization_switch.LocalizationSelector` validates source observations with
the existing `rtk_mission.fix_check` and `robot_navigation.checked_map/checked_pose`.
For a change, it requires confirmation of standstill, an image acquired after
standstill, and at least three distinct fresh source observations across at
least one second. The initial scene age limit is 90 seconds (configurable 10–120)
to accommodate current inference latency; images from before the stop are not
accepted. A valid active mode may be retained while moving; changes require
stopping and checking again. Missing/invalid current localization recommends
stop, not instantaneous failover. A GPS waypoint and a map target are different
coordinate frames; a GPS mission cannot continue indoors until a reviewed
map-aligned destination and route exist.

## Evidence and handoff

- `platform_get_status` now includes raw `gnss` quality and fix/heading ages,
  in addition to current mode and RTK mission status.
- Vision should use the existing capture and description tools, report
  `scene=indoor|outdoor|transition|unknown`, actual capture ID, capture timestamp
  from the sensor owner, and short visible evidence (sky/ceiling, walls, doorway,
  etc.). Never invent timestamps or use the model answer time as capture time.
- Navigation can review both signals through Gamma. Camera semantics alone
  cannot make a stale pose valid or prove clearance.
- **Not yet a live automatic handoff:** the existing PL flags enforce exclusive
  source ownership. The selector is a tested advisory component, not yet called
  by PL at runtime. It returns `motion_authorized=false` in every case.
  Production handoff needs standstill feedback, capture metadata integration,
  exclusive sensor/pose transition, verified relocalization / surveyed frame
  alignment, and a fresh locally reviewed route. Do not remove the current
  source exclusivity guards or start two camera owners. Outdoor-only RTK tests
  can proceed independently after physical commissioning.

Test: `python3 -m unittest discover -s tests -p 'test_localization_switch.py' -v`
