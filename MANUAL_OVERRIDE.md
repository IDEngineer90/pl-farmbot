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
- This override does not require GNSS, RTAB-Map, agent authorization, or
  a valid autonomy plan. Hardware/serial/watchdog faults, stale/blocked
  depth, active arm scan, maintenance and controller settling remain vetoes.
  The camera check only covers its observed sectors: the operator must have
  direct view of the base's entire intended swept area.
- While the override is active, the bridge rejects agent motion/start/resume,
  detour requests, and mode-related movement commands. The existing read-only
  status reports `local_manual_override: true`; agents must report it to Gamma.
  Stop commands remain permitted. The bridge cannot release the local latch.
- Stop the machine and click **Release manual override (stopped)** locally.
  A new review and grant are needed for RTK start/resume. No automatic replay.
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
   under a missing or blocked depth frame stops.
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
