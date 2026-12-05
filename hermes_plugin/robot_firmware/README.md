# robot_firmware

Hermes plugin that lets an agent compile and flash new firmware onto the
two microcontrollers this project drives, without the robot being able to
move while that's happening.

## Targets

| target     | board            | owns the USB port normally        | maintenance handshake |
|------------|------------------|------------------------------------|------------------------|
| `teensy41` | Teensy 4.1 (AR4 arm) | `rover_control`'s `_arm` connection (in-process) | `arm_enter_maintenance` / `arm_exit_maintenance` |
| `mega`     | Arduino Mega (platform/digger) | `PL3.7.py`'s `arduino` serial handle (separate process, via its loopback bridge) | `platform_enter_maintenance` / `platform_exit_maintenance` |

## Why this depends on rover_control

This plugin never opens either USB port itself. Two different processes
already hold those ports open for their entire run (see `rover_control`'s
own `tools.py` header comment for why a second, independent connection to
the same serial port is a real, previously-hit bug class in this project,
not a theoretical one). So instead `firmware_upload`/`firmware_verify`
call straight into `rover_control`'s already-registered tool handlers
(`arm_enter_maintenance`/`platform_enter_maintenance` and their `_exit`
counterparts) as plain Python function calls - both plugins run under the
same Hermes instance/process, so this is a normal import, not a new
network hop. If `rover_control` hasn't loaded, every tool here that needs
the handshake fails with a clear error rather than crashing at import
time; `firmware_build`/`firmware_get_build_log`/`firmware_list_targets`/
`firmware_get_version` don't need it and still work standalone.

## The maintenance-mode contract

- `firmware_upload` enters maintenance mode first: stops the target,
  disconnects/closes its serial connection, and makes every movement tool
  for that subsystem (`arm_move_joints`, `platform_drive`, etc.) fail
  outright until maintenance mode is exited - not best-effort, a hard
  block at the connection layer.
- On a successful upload, maintenance mode **stays engaged**. You must
  call `firmware_verify` next - that's the only thing that resumes
  movement (by calling `*_exit_maintenance`).
- On a failed upload or a failed verify, maintenance mode **stays
  engaged** on purpose. The device is in an unknown state; call
  `firmware_restore` to roll back to a known-good build rather than
  resuming movement blind.

Normal flow once a coding agent has written new source:

```
firmware_build(target="teensy41", source="<new .ino text>", revision="<commit>")
  -> {"build_id": "teensy41-v7", "compile_ok": true, ...}
firmware_upload(target="teensy41", build_id="teensy41-v7")
  -> flashes it, leaves maintenance mode engaged
firmware_verify(target="teensy41", build_id="teensy41-v7")
  -> probes the device, marks teensy41-v7 active, exits maintenance mode
```

If `firmware_verify` fails:

```
firmware_restore(target="teensy41")
  -> re-uploads + re-verifies the last build_id that previously passed
     firmware_verify (or pass build_id explicitly for an older one)
```

## On-disk layout

```
firmware/<target>/
  versions/<build_id>.ino      # permanent, immutable - the actual source history
  builds/<build_id>/
    <build_id>/<build_id>.ino  # arduino-cli's sketch copy (same content)
    build_log.txt              # full compiler output
    metadata.json              # revision/based_on/compile_ok/created_ts
    (compiled binary output from arduino-cli --output-dir)
  state.json                   # active_build_id, last_verified_build_id, uploads[]
```

`versions/<build_id>.ino` is never overwritten - every build gets its own
file, so there's a durable history independent of git, and
`firmware_restore` is just "re-run upload+verify against an older
build_id" with nothing special-cased.

## Requirements

- `arduino-cli` installed on the Pi and on `PATH` (or set
  `ARDUINO_CLI_PATH`). Used for `firmware_build` (both targets) and for
  `firmware_upload` on `mega`.
- `arduino-cli core install arduino:avr` (Mega).
- `arduino-cli core install teensy:avr --additional-urls https://www.pjrc.com/teensy/package_teensy_index.json`
  (Teensy 4.1 - needed for `firmware_build`'s compile step; requires
  Teensyduino's board package).
- PJRC's `teensy_loader_cli` installed on the Pi and on `PATH` (or set
  `TEENSY_LOADER_CLI_PATH`). Used instead of arduino-cli's upload recipe
  for `firmware_upload` on `teensy41` specifically - see "Physical button
  press (Teensy 4.1 only)" below for why.

## Physical button press (Teensy 4.1 only)

A Teensy only reboots into its bootloader by itself if the sketch
currently running on it is alive to catch the software reboot request. A
first-ever flash, a crashed sketch, or certain power states have nothing
to catch that request - the only way in then is the small physical
button on the board, which an agent obviously can't press.

`firmware_upload` handles this by giving `teensy_loader_cli` a short,
bounded first attempt (`TEENSY_BUTTON_PROBE_TIMEOUT_S`, default 8s)
instead of blocking indefinitely. If no device answers in that window, it
returns:

```json
{"target": "teensy41", "build_id": "...", "status": "needs_physical_action",
 "action_required": "Press the small white PROGRAM/RESET button on the Teensy 4.1 board now, then call firmware_upload again with the same build_id - the USB port is still released, this is safe to retry."}
```

Maintenance mode stays engaged either way, so relaying that message to a
human and calling `firmware_upload` again with the same `build_id` is
always safe - nothing needs to be re-entered or rebuilt.

This whole path is **not yet validated against real hardware** - the
exact `teensy_loader_cli` invocation and arduino-cli's `.hex` output
filename convention are best-effort assumptions (see `_find_hex`'s and
`_upload_teensy`'s comments in `tools.py`), not confirmed on a bench.

## Known limitation

`firmware_verify`/`firmware_get_version` can only confirm the device is
**alive** - the Mega's existing `"I"` → `"PLBASE"` identify handshake, or
the Teensy's JSON `get_joints()` status query. Neither sketch currently
reports a build-id/version string over serial, so there is no way to
cryptographically or numerically confirm the bytes actually on the chip
match a specific `build_id`. "Verified" means "didn't brick", not
"confirmed to be exactly this build." Closing this gap means adding a
version-report command to both sketches first.
