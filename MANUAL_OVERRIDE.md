# Local console manual priority

PL owns the base Arduino serial connection. Local UI buttons, W/A/S/D, X and
Escape act on PL directly, not on Hermes, Paperclip, a gateway key or a mission
grant.

- X, Escape or either STOP button latches local manual ownership and attempts
  both Arduino stop commands (wheel and auxiliary), even when the last cached
  wheel command is already STOP. If an active RTK mission exists, end that
  executor and pause the saved mission without deleting it. Cancel timed
  drive renewals, invalidate Phase 4/native mapping tickets, cancel the metric
  controller, and revoke the one-use RTK activation grant.
- A direction input while another controller owns or is moving the base
  performs that stop/takeover first. Press a direction again after checking
  physically stopped and clear. Each eligible click/key input issues a
  bounded 350 ms local wheel jog, not an indefinite movement command. A change
  of direction also stops first. The initial pulse length is a software default
  for bench validation, not a measured physical stopping time.
- Both manual modes ignore GNSS, RTAB-Map, mission state, network and agent
  permission. A failed mission checkpoint is logged, not a condition for
  a human jog. The manual latch remains active and automation cannot be
  released while mission state is unavailable.
- **Assisted manual:** keep the existing camera freshness and obstacle veto.
- **DIRECT MANUAL RECOVERY (no camera veto):** select this distinct local
  console button. It first sends both base stop commands and latches manual
  ownership. Select Precision locally if it is off; verify actual measured
  low-speed firmware response during commissioning (the legacy P command is
  only a toggle, not speed feedback). The W/A/S/D keys and direction buttons
  then issue bounded 200 ms jogs independent of GPS, mapping, missing/stale
  depth, or a front obstacle indication. The depth trip remains visible
  as a warning and is not cleared to make an autonomous route look safe.
  Use only under direct view of the entire intended path, with drive
  hardware and the independent stop chain verified. Do not use as an
  autonomous bypass. A single input changes direction only after issuing
  stop; press the direction again after confirming standstill.
- The local console remains available on a missing/failed RealSense
  startup, with the manual latch set and automation release refused until
  restarting with working camera acquisition. No new sensor owner is started.
- Arm scanning is not a permission veto for either local manual mode,
  including local Precision selection. Local direct recovery may jog the
  base while a scan hold exists, without opening the Teensy, requesting a
  new arm stop from PL or waiting for arm acknowledgment. The scan hold
  stays intact for autonomous motion. The console warns the arm may still
  be moving. The scan worker rejects further scan steps when it observes
  manual ownership, and scan captures acquired during takeover are rejected.
  An already dispatched joint movement can remain in flight: the existing
  scan worker's exception/stop handling still applies but is not synchronized
  with the human's base command. Do not infer simultaneous arm/base
  collision clearance. Physically inspect the entire swept area before
  each local recovery jog. The scanner's existing requirement for physical
  base/aux isolation is not overridden by software.
- Actual device constraints remain: Arduino communication/maintenance, a
  previous unconfirmed stop, watchdog health, or a settling controller.
  These are not agent permissions. A
  physically disconnected, faulty or reflashing motor controller cannot
  safely be steered by software. The independent base/arm emergency stop
  must remain effective separately. The camera override stays base-only.
- While the override is active, the bridge rejects agent motion/start/resume,
  detour requests, and mode-related movement commands. The existing read-only
  status reports `local_manual_override: true`, `local_direct_recovery`,
  and `camera_start_error`; agents must report local ownership to Gamma.
  Stop commands remain permitted. The bridge cannot release the local latch.
- Stop the machine and click **Release manual override (stopped)** locally.
  An existing scan hold still blocks returning control to autonomy until the
  arm is physically parked and the existing scan-release tool verifies
  parked state and fresh clearance; that administrative release can run
  with the manual latch set when the base is stopped. A new review and
  grant are needed for RTK start/resume. No automatic replay.
  This is a process-local latch, not a safety-rated hardware emergency stop.
  The separate Teensy arm and isolated auxiliary are not enabled by a base
  jog. Existing auxiliary controls remain restricted during configured
  autonomy or the manual latch; this change is intentionally base-only.

## Bench checks before reconnecting drive power

1. Run the mocked unit suite. With the Arduino present but motor power
   isolated, verify X/Escape and both STOP buttons send S and X even in AUTO.
2. Validate an RTK grant is revoked on takeover, and an active simulated
   mission pauses without losing the waypoint index. Check
   `platform_get_status` and rejected agent movement requests.
3. Verify the direction input after stopping sends a bounded jog, its timer
   expires, stale timer callbacks cannot undo takeover and repeated input
   under a missing or blocked depth frame stops in assisted mode. On
   isolated motor power, explicitly select direct recovery, verify that the
   same missing/blocked camera does not prevent the local short jog, and that
   the warning remains while a hardware watchdog/stop fault still vetoes
   movement. With both modes test stale timer callbacks, release and the
   agent motion rejection. Verify camera-unavailable startup with the
   existing motor power isolated.
4. Validate physical stop independently before enabling motors. Measure
   button-to-motor-stop time, test bus/USB failures, disconnected controllers,
   frozen UI, lost process and loss of power. A GPIO/Arduino hardware stop
   chain or suitably designed independent emergency stop shall not depend on
   Tk, Pi, the shared serial link, network or an AI. The actual independent
   arm stop circuit must be commissioned separately.
5. Only after the measured hardware checks, try low-speed supervised jogs in
   open space. No software serial write acknowledgment establishes
   mechanical standstill. GUI input has no hard real-time guarantee.

Tests: `python3 -m unittest discover -s tests -p 'test_rtk_pl_wiring.py' -v`
and `python3 -m unittest discover -s tests -p 'test_manual_drive_pulse.py' -v`.

The existing backup-first `install_rtk_agent_assist.py` installer also patches
the existing scan/sequence plugin guards if those modules are installed.
It does not add scanner tools or replace unrelated local implementations.
Restart idle Hermes workers only after reviewing the dry run. Test
`python3 -m unittest discover -s tests -p 'test_scan_manual_priority.py' -v`.
