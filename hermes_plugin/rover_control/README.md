# rover_control Hermes plugin

All platform, arm and gripper control tools now call the HTTP bridge hosted by
`PL3.7.py` on the Pi at `http://127.0.0.1:8765/command`. Only that controller
process opens the robot serial connections. Multiple Hermes profiles can use
these tools without each opening its own Teensy/Nano connection.

## Install / update

Copy this folder to the plugin location used by each Hermes profile (commonly
`~/.hermes/plugins/rover_control/`). Set `ROVER_PROJECT_DIR` in the actual Hermes
process environment. Enable the plugin and restart Hermes to unload the old
serial-owning plugin and refresh schemas. For a systemd service, put environment
variables in its service configuration; an interactive shell export is not enough.

Run the updated `PL3.7.py` before calling tools. The plugin itself no longer needs
pyserial, but the controller does. Stop all old plugin/controller processes during
migration; old installed plugin copies are not automatically replaced.

See the repository's **UNIFIED_CONTROLLER.md** for deployment, controller device
settings, recovery, limitations, and the complete return-contract change.

## Arm / gripper tools

Existing arm/gripper command names and motion arguments are retained. All device
operations (including pose reads) return an `action_id` promptly. Poll
`arm_get_action(action_id)` for the result; `accepted` is not completion.
`arm_get_status` returns service state without serial access.

Only one arm/gripper operation is active at a time; conflicts return `arm busy`.
Results are retained for the last 256 actions. Optional `request_id` prevents
repeat execution within the same controller lifetime; no automatic motion retries
are performed. Controller restart invalidates action/retry history.

`arm_stop` and `robot_stop` bypass normal operation scheduling, latch out new
commands, and report stop delivery, **not physical stop confirmation**. Firmware
may only accept mid-motion stop in streaming mode. Recovery requires physical
inspection and a deliberate controller restart. They do not claim to halt the
Nano gripper servo.

Full/ordered homing preserves this robot's documented order. Combined J1/J2
homing is rejected on this digger. Setup-only parameter/configuration/zeroing
commands are not exposed as tools.

The legacy LL/RJ/MJ dig/seedling programs are not migrated to v8 and cannot run
from the controller GUI. GUI homing does use the shared v8 service.

## Existing platform features

- Platform drive and third-motor pulses remain capped at two seconds.
- `platform_get_gps` remains a clearly marked mock; GNSS is disabled in PL3.7.
- Mission progress persists in `mission_state.json`. Mission pause/cancel retain
  their platform-only stop behavior; use `robot_stop` for a combined inhibited stop.
- Camera capture returns a `capture_id`. Use that exact ID for depth queries.
- Captures retain the existing five-minute/ten-entry cache with lazy eviction.
- `platform_describe_image` reads a saved image and calls Moondream via laptop
  Ollama (`OLLAMA_URL` / `OLLAMA_MODEL`). It never opens the camera itself.
- `robot_log_event` keeps permanent event history and optional archived images.

The loopback bridge is intended for trusted local callers. No public/LAN service
or authentication configuration is introduced by this migration.
