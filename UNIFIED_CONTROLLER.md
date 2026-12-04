# Unified v8 arm controller migration

Prepared against repository base `de8f31afcdaae71e9f36f467101d00200a366a36`.
The user confirmed the installed Teensy firmware is v8/v8.1 JSON.

## What changes

`PL3.7.py` hosts one `ArmService`, alongside its existing platform HTTP bridge.
The service owns one lazy Teensy connection and one lazy Nano connection.
Hermes profiles never construct hardware clients. Their arm/gripper tools all
call the loopback bridge at `127.0.0.1:8765/command`.

One worker handles complete device operations, including all stages of homing.
Concurrent operations return `arm busy`, rather than being silently queued for
later movement. Status, result polling, and stop requests bypass that worker.
The existing Tkinter Home AR4 button submits to this same service.

The controller imports hardware dependencies only when connecting. The Hermes
plugin no longer requires pyserial. The Pi controller still requires pyserial
and its existing RealSense/OpenCV/NumPy/GUI environment.

## Files

- `arm_service.py`: argument/limit validation, tracked actions, serial ownership,
  v8 backend, cancellation gates, bounded Nano reads, and HTTP dispatch helper.
- `PL3.7.py`: hosts the service, adds dispatch and stop-all, routes GUI homing,
  serializes base writes, and shuts down the service on GUI exit.
- `hermes_plugin/rover_control/`: thin HTTP handlers, revised schemas/manifest.
- `ar4_v8_client.py`: refuses a joint move if current external-axis position
  cannot be read; it no longer substitutes zero targets.
- `test_arm_service.py`: simulated devices and real loopback HTTP tests.

The vendored `ARrobots/ARrobot.py` is unchanged.

## Deployment

1. Stop the existing PL3.7 controller and all old rover_control plugin instances
   before starting the new controller. Old installed plugin copies still contain
   direct serial clients until replaced and their Hermes processes restarted.
2. Apply the patch on a development branch, or copy the changed files from this
   package into a development checkout, preserving relative paths. Keep the
   existing working checkout for rollback.
3. Copy the updated `hermes_plugin/rover_control/` folder into every installed
   rover_control plugin location used by your bots. Restart those Hermes processes
   so the old serial objects are closed and the new schemas are loaded.
4. Configure the following in the environment that starts **PL3.7.py**:

   | Variable | Meaning / default |
   | --- | --- |
   | `AR4_V8_PORT` | Teensy device, default `/dev/ttyACM0` |
   | `AR4_V8_BAUD` | Default `115200`; use the setting verified on your hardware |
   | `AR4_NANO_PORT` | Required for gripper use; no guessed default |
   | `AR4_NANO_BAUD` | Default `9600` |

   Keep `ROVER_PROJECT_DIR` set in the Hermes environment for image path access.
   The bridge remains loopback-only. Remote desktop bots should delegate to
   Pi-hosted bots; this change does not expose an unauthenticated LAN endpoint.
5. Start `python PL3.7.py` in the robot's existing environment. Startup does not
   home or move the arm, or load/overwrite calibration parameters.
6. Check `GET /health` and `arm_get_status` first. These do not connect to hardware.
   Then, when ready for a read-only device check, call `arm_get_pose` and poll its
   action ID. Physical motion validation is a separate operator-controlled step.

The HTTP client timeout remains five seconds because device commands return
an action ID promptly; the HTTP request does not wait for a long movement.

## Changed return contract

Existing arm/gripper tool names and motion arguments remain available. Their
**return values are now asynchronous**, including pose/joint reads:

```json
{"action_id":"<instance>:<action>","state":"accepted","physical_completion_verified":false}
```

Call `arm_get_action` with that `action_id` until the state is terminal:

| State | Meaning |
| --- | --- |
| `accepted` | Worker scheduled; not a completion acknowledgement |
| `running` | Device operation in progress |
| `stop_requested` | Stop requested; worker may still be waiting for firmware |
| `completed` | Device operation returned successfully; inspect `result` |
| `failed` | Operation failed; inspect `error`; service inhibited |
| `cancelled` | Worker ended after cancellation; not proof motors stopped |

For a pose read, the final `result` contains `pose`. For movement it contains
its firmware reply. No state independently proves physical target attainment
or successful grasping. Status is software/controller status, not a live motor
stopped sensor.

`arm_get_status` returns `active_action_id`, `inhibited`, and a controller
instance ID without querying serial. It remains responsive during motion.

Update any existing code that expected `arm_get_pose` to immediately return
`pose`, or assumed an `arm_move_*` return meant the move had finished.

## Retries and history

Arm operations accept an optional `request_id`. Reusing the same key with the
same arguments in the same controller lifetime returns the same operation;
different arguments are rejected. Plugin handlers generate a key if omitted
and return it on ambiguous transport failures. They never retry motion automatically.

The last 256 action records are retained in memory. Compact request-ID records
remain for the controller lifetime; if a result has expired, the key is rejected
rather than executing again. These request records grow with session usage.
Neither actions nor request IDs survive a process restart. A restart or unknown
result requires checking robot state before any new motion; do not blindly retry.

## Stop and fault behavior

`arm_stop` requests a software stop through the shared arm connection without
waiting for the normal worker. A write gate prevents later commands/homing
stages from being sent after the stop latch. It does not open a new connection
just to issue a stop.

`robot_stop` independently attempts wheel stop (`S`), third-motor stop (`X`),
and arm stop, reporting all outcomes even when a subsystem fails. It puts the
base in MANUAL and inhibits subsequent drive/aux commands, including UI/autonomy
writes. This corrects the old combined stop that only sent the wheel stop.

An arm fault also attempts a stop through the existing connection.
A stop or arm fault inhibits further arm/gripper commands. Inspect the physical
robot and recover/restart the controller deliberately before resuming. Restarting
clears the software latch; it does not itself stop, re-home, or verify the hardware.

The vendored v8 client's stop documentation says mid-motion stop reception is
limited to streaming/spline execution. Therefore this migration **does not
promise an immediate physical stop during ordinary movement or homing**.
`physical_stop_confirmed` remains false. It also does not claim to halt a gripper
servo already moving. Actual firmware stop behavior needs a controlled bench
check; retain the physical emergency-stop method.

Linux serial connections request pyserial's exclusive locking. This coordinates
other cooperating exclusive openers; old scripts that ignore that lock can still
interfere. Stop the controller before running standalone calibration/bring-up
scripts. Do not run them simultaneously or pass legacy commands to v8 firmware.

## Existing legacy sequences

The old `planting_sequence.py` programs use LL/RJ/MJ and combinations of Cartesian
poses with J7/J8/J9 positions. Those combinations cannot safely be guessed into
sequential v8 moves. This migration preserves those source files, but blocks their
three GUI entry points with an explanation. GUI homing is migrated to v8.

Converting the digging/.ar4/seedling programs is a separate remaining task:
verify the installed firmware's simultaneous Cartesian/external-axis command
contract, convert the sequence to the shared backend, preserve ordering and
auger cleanup, and test the physical paths. No planting success is claimed here.

Existing standalone calibration capture remains offline/exclusive maintenance:
stop PL3.7 first. It is not exposed as a tool by this change.

## Homing and limits

Full homing preserves J9 → J7/J8 → J2 → remaining arm joints and J1 offset 12.0.
Ordered partial homing preserves the established relative order. Combined J1/J2
homing is now rejected for this digger configuration.

Joint and external-axis limits are validated in the controller, including finite
numbers and speed bounds. Missing/invalid limit configuration rejects those
moves. Existing J1/J9 configuration uncertainties remain documented in
`ar4_v8_defaults.json`; this migration does not resolve them or change calibration.
Cartesian reach checking remains a loose bound, not collision/path planning.

## Verification

```bash
python -m unittest test_arm_service -v
python -m py_compile arm_service.py PL3.7.py ar4_v8_client.py
```

Tests use simulated hardware and loopback HTTP. They do not import/start the
RealSense/Tkinter application or operate a serial device. `ARDUINO_MOCK=1` alone
still does not simulate the camera or arm and is not a whole-robot simulator.

The existing hand-eye test suite also requires OpenCV. It could not run in the
preparation environment because `cv2` was unavailable. No camera/arm/firmware
physical test or deployment was performed.
