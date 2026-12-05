# tools.py - handler implementations for robot_firmware's tools.
#
# Compiles and flashes new firmware onto the two microcontrollers this
# project drives - the Teensy 4.1 (the AR4 arm, owned by rover_control's
# `_arm` connection) and the Arduino Mega (the platform/digger "base
# Arduino", owned by PL3.7.py's serial.Serial `arduino` handle). Neither
# USB port is ever opened directly by THIS plugin while its normal owner
# might also be touching it - see the maintenance-mode handshake below,
# which is the whole reason this plugin depends on rover_control rather
# than just shelling out to arduino-cli on its own.
#
# Every handler follows Hermes's contract: def handler(args, **kw) -> str,
# returns a JSON string, never raises - errors come back as {"error": "..."}.
#
# KNOWN LIMITATION: firmware_verify/firmware_get_version can only confirm
# the device is ALIVE and responds to its existing identify/status query
# (the Mega's "I" -> "PLBASE" handshake, the Teensy's JSON get_joints()) -
# neither sketch currently reports a build-id/version string over serial,
# so there is no way to cryptographically or even just numerically confirm
# the bytes actually on the chip match a specific build_id. That requires
# the firmware itself to grow a version-report command first; until then,
# "verified" means "didn't brick", not "confirmed to be exactly this build."

import json
import os
import subprocess
import sys
import threading
import time

_PROJECT_DIR = os.environ.get("ROVER_PROJECT_DIR")
if _PROJECT_DIR and _PROJECT_DIR not in sys.path:
    sys.path.insert(0, _PROJECT_DIR)

import serial_ports                      # noqa: E402
from ar4_v8_client import AR4RobotV8     # noqa: E402

# rover_control owns both real USB connections (_arm for the Teensy,
# PL3.7.py's bridge for the Mega) - this plugin reaches them through its
# already-registered tool handlers (arm_enter_maintenance/
# platform_enter_maintenance and their _exit counterparts), not by opening
# either port itself. This import only works if rover_control has already
# loaded as a sibling Hermes plugin package (see its own __init__.py's
# relative imports, which prove Hermes loads each plugin dir as a package
# named after itself) - degrades to a clear error at call time rather than
# an import-time crash, so firmware_build/firmware_get_build_log (which
# don't need the handshake) still work even if rover_control isn't loaded.
try:
    from rover_control import tools as _rover_tools
except ImportError:
    _rover_tools = None

ARDUINO_CLI = os.environ.get("ARDUINO_CLI_PATH", "arduino-cli")
BUILD_TIMEOUT_S = 120
UPLOAD_TIMEOUT_S = 90
PROBE_TIMEOUT_S = 5.0

# Teensy 4.1 only reboots into its bootloader by itself if the CURRENTLY
# RUNNING sketch is alive to catch the software reboot signal - a first
# flash, a crashed sketch, or certain power-up states have nothing to
# catch it, and the only way in is the small physical button on the
# board. An agent can't press that button, so teensy_loader_cli is used
# directly (not through arduino-cli's upload recipe, which doesn't expose
# this) with a short, bounded first attempt - if no device answers within
# that window, firmware_upload returns a "needs_physical_action" status
# instead of hanging, so the agent can relay "press the button now" to a
# human and retry. NOT yet validated against real hardware - PJRC's own
# -w flag ("wait for device") would be the natural way to let a human
# press it while this blocks, but TEENSY_BUTTON_PROBE_TIMEOUT_S's shorter,
# ask-first approach was chosen so a human watching chat actually finds
# out they need to act, rather than a tool call just silently blocking.
TEENSY_LOADER_CLI = os.environ.get("TEENSY_LOADER_CLI_PATH", "teensy_loader_cli")
TEENSY_MCU = "TEENSY41"
TEENSY_BUTTON_PROBE_TIMEOUT_S = 8

_FIRMWARE_DIR = os.path.join(_PROJECT_DIR, "firmware") if _PROJECT_DIR else "firmware"

# "maintenance": which rover_control handshake pair owns this target's USB
# port - "arm" -> arm_enter_maintenance/arm_exit_maintenance (Teensy, lives
# inside this same Hermes process), "platform" -> platform_enter_maintenance/
# platform_exit_maintenance (Mega, relayed to PL3.7.py's bridge).
TARGETS = {
    "teensy41": {
        "fqbn": "teensy:avr:teensy41",
        "baud": 115200,
        "maintenance": "arm",
        "port_env": "TEENSY_PORT",
    },
    "mega": {
        "fqbn": "arduino:avr:mega",
        "baud": 9600,
        "maintenance": "platform",
        "port_env": "ARDUINO_PORT",
    },
}


def _error(message):
    return json.dumps({"error": message})


def _ok(data):
    return json.dumps(data)


# ------------------------------------------------------------------
# On-disk layout: firmware/<target>/versions/<build_id>.ino (permanent,
# never overwritten), firmware/<target>/builds/<build_id>/ (sketch copy +
# compiled output + build_log.txt + metadata.json), firmware/<target>/
# state.json (active_build_id, last_verified_build_id, upload attempts).
# Gitignored - this is runtime-generated data, same category as captures/
# history/calibration already are.
# ------------------------------------------------------------------

def _target_dir(target):
    return os.path.join(_FIRMWARE_DIR, target)


def _versions_dir(target):
    return os.path.join(_target_dir(target), "versions")


def _builds_dir(target):
    return os.path.join(_target_dir(target), "builds")


def _build_dir(target, build_id):
    return os.path.join(_builds_dir(target), build_id)


def _state_path(target):
    return os.path.join(_target_dir(target), "state.json")


def _load_state(target):
    try:
        with open(_state_path(target)) as f:
            return json.load(f)
    except Exception:
        return {}


def _save_state(target, state):
    os.makedirs(_target_dir(target), exist_ok=True)
    with open(_state_path(target), "w") as f:
        json.dump(state, f, indent=2)


def _build_meta_path(target, build_id):
    return os.path.join(_build_dir(target, build_id), "metadata.json")


def _save_build_meta(target, build_id, meta):
    os.makedirs(_build_dir(target, build_id), exist_ok=True)
    with open(_build_meta_path(target, build_id), "w") as f:
        json.dump(meta, f, indent=2)


def _load_build_meta(target, build_id):
    try:
        with open(_build_meta_path(target, build_id)) as f:
            return json.load(f)
    except Exception:
        return None


def _list_build_ids(target):
    versions_dir = _versions_dir(target)
    if not os.path.isdir(versions_dir):
        return []
    prefix = f"{target}-v"
    ids = []
    for name in os.listdir(versions_dir):
        if name.startswith(prefix) and name.endswith(".ino"):
            ids.append(name[:-4])
    ids.sort(key=lambda bid: int(bid[len(prefix):]))
    return ids


def _next_build_id(target):
    existing = _list_build_ids(target)
    prefix = f"{target}-v"
    n = (int(existing[-1][len(prefix):]) + 1) if existing else 1
    return f"{prefix}{n}"


# One RLock per target (not one global lock) so teensy41 and mega work can
# proceed concurrently, but firmware_build/firmware_upload/firmware_verify/
# firmware_restore on the SAME target are serialized - without this, two
# concurrent firmware_build calls can both read the same "existing" build
# list before either writes, both compute the same next build_id, and the
# second silently overwrites the first's supposedly-immutable .ino. RLock
# because firmware_restore calls firmware_upload/firmware_verify while
# already holding this same lock.
_target_locks_guard = threading.Lock()
_target_locks = {}


def _lock_for(target):
    with _target_locks_guard:
        lock = _target_locks.get(target)
        if lock is None:
            lock = threading.RLock()
            _target_locks[target] = lock
        return lock


# ------------------------------------------------------------------
# Maintenance-mode handshake - calls straight into rover_control's own
# tool handlers (same process), never opens either USB port itself.
# ------------------------------------------------------------------

def _require_ack(result, cfg):
    """Require an EXPLICIT positive acknowledgement, not just "no error
    key" present. rover_control's platform_enter_maintenance/
    platform_exit_maintenance now translate the bridge's own error shape
    ({"msg": "error", ...}) into {"error": ...} at the source, but this is
    kept as a second, independent check rather than relying on that
    alone - firmware_upload's whole safety story (don't flash while the
    controller might still own the port) depends on genuinely knowing the
    handshake succeeded, not on the absence of one particular key."""
    if "error" in result:
        return result
    if cfg["maintenance"] == "platform" and result.get("msg") != "ack":
        return {"error": f"unexpected reply from platform maintenance handshake: {result}"}
    if cfg["maintenance"] == "arm" and "status" not in result:
        return {"error": f"unexpected reply from arm maintenance handshake: {result}"}
    return result


def _enter_maintenance(cfg):
    if _rover_tools is None:
        return {"error": "rover_control plugin not loaded - robot_firmware depends on it for the maintenance-mode handshake"}
    fn = _rover_tools.arm_enter_maintenance if cfg["maintenance"] == "arm" else _rover_tools.platform_enter_maintenance
    try:
        result = json.loads(fn({}))
    except Exception as e:
        return {"error": str(e)}
    return _require_ack(result, cfg)


def _exit_maintenance(cfg):
    if _rover_tools is None:
        return {"error": "rover_control plugin not loaded"}
    fn = _rover_tools.arm_exit_maintenance if cfg["maintenance"] == "arm" else _rover_tools.platform_exit_maintenance
    try:
        result = json.loads(fn({}))
    except Exception as e:
        return {"error": str(e)}
    return _require_ack(result, cfg)


def _find_hex(build_dir, build_id):
    """arduino-cli's --output-dir names compiled output after the sketch
    folder's basename (<build_id>.ino.hex) - this is the one filename
    convention actually observed from arduino-cli's docs, not verified
    against a real Teensy core's output, which may differ."""
    candidate = os.path.join(build_dir, f"{build_id}.ino.hex")
    if os.path.isfile(candidate):
        return candidate
    hex_files = [f for f in os.listdir(build_dir) if f.endswith(".hex")]
    if len(hex_files) == 1:
        return os.path.join(build_dir, hex_files[0])
    raise RuntimeError(
        f"could not find a single compiled .hex in {build_dir} "
        f"(found: {hex_files or 'none'}) - firmware_build may not have produced one"
    )


def _default_port(cfg):
    if cfg["maintenance"] == "arm" and _rover_tools is not None:
        return _rover_tools.TEENSY_PORT
    return os.environ.get(cfg["port_env"])


def _probe_alive(target, cfg):
    """Liveness probe only - see this file's header KNOWN LIMITATION. Must
    be called while maintenance mode is already engaged (the port's owner
    has disconnected), otherwise this would be a second live connection to
    a port something else is using - the exact hazard rover_control's own
    header comment rejects."""
    enter = _enter_maintenance(cfg)  # idempotent - reconfirms the port, doesn't re-stop anything
    if "error" in enter:
        raise RuntimeError(enter["error"])
    port = enter.get("port") or _default_port(cfg)
    if not port:
        raise RuntimeError("no USB port known for target - maintenance handshake didn't report one")

    if cfg["maintenance"] == "platform":
        return serial_ports._probe_arduino(port, cfg["baud"], PROBE_TIMEOUT_S)

    probe = AR4RobotV8(port=port, baudrate=cfg["baud"], timeout=PROBE_TIMEOUT_S)
    try:
        if not probe.connect():
            return False
        return probe.get_joints() is not None
    finally:
        probe.disconnect()


# ------------------------------------------------------------------
# Tools
# ------------------------------------------------------------------

def firmware_list_targets(args, **kw):
    out = []
    for name, cfg in TARGETS.items():
        state = _load_state(name)
        out.append({
            "target": name,
            "fqbn": cfg["fqbn"],
            "maintenance_handshake": cfg["maintenance"],
            "active_build_id": state.get("active_build_id"),
            "last_verified_build_id": state.get("last_verified_build_id"),
            "known_build_ids": _list_build_ids(name),
        })
    return _ok({"targets": out})


def firmware_get_version(args, **kw):
    target = args.get("target")
    cfg = TARGETS.get(target)
    if cfg is None:
        return _error(f"unknown target {target!r}; known targets: {list(TARGETS)}")

    state = _load_state(target)
    return _ok({
        "target": target,
        "recorded_active_build_id": state.get("active_build_id"),
        "last_verified_build_id": state.get("last_verified_build_id"),
        "note": (
            "This only reports what firmware_verify last recorded - it does "
            "NOT re-probe the device (use firmware_verify for that). Neither "
            "sketch reports a build-id/version string over serial yet, so "
            "there's no way to confirm the running code still matches this "
            "if something else flashed the board outside this pipeline."
        ),
    })


def firmware_build(args, **kw):
    target = args.get("target")
    source = args.get("source")
    cfg = TARGETS.get(target)
    if cfg is None:
        return _error(f"unknown target {target!r}; known targets: {list(TARGETS)}")
    if not isinstance(source, str) or not source.strip():
        return _error("source (the full .ino text) is required")

    # Build-id allocation + the files that name depends on must be atomic
    # per target - without this lock, two concurrent firmware_build calls
    # can both see the same "existing" versions list, both compute the
    # same next build_id, and the second silently overwrites the first's
    # supposedly-immutable .ino (reproduced: two concurrent calls both
    # getting teensy41-v1).
    with _lock_for(target):
        build_id = _next_build_id(target)
        versions_dir = _versions_dir(target)
        os.makedirs(versions_dir, exist_ok=True)
        ino_path = os.path.join(versions_dir, f"{build_id}.ino")

        build_dir = _build_dir(target, build_id)
        # arduino-cli requires the sketch folder's basename to match its
        # .ino file's basename - a separate copy from versions/, not a
        # symlink, so versions/<build_id>.ino stays the single immutable
        # historical record even if a later build/compile step ever
        # touches files under builds/.
        sketch_dir = os.path.join(build_dir, build_id)
        os.makedirs(sketch_dir, exist_ok=True)
        sketch_path = os.path.join(sketch_dir, f"{build_id}.ino")

        with open(ino_path, "w", newline="\n") as f:
            f.write(source)
        with open(sketch_path, "w", newline="\n") as f:
            f.write(source)

        try:
            proc = subprocess.run(
                [ARDUINO_CLI, "compile", "--fqbn", cfg["fqbn"], "--output-dir", build_dir, sketch_dir],
                capture_output=True, text=True, timeout=BUILD_TIMEOUT_S,
            )
            log = (proc.stdout or "") + (proc.stderr or "")
            compile_ok = proc.returncode == 0
        except FileNotFoundError:
            log = f"{ARDUINO_CLI} not found - is arduino-cli installed and on PATH? Set ARDUINO_CLI_PATH to override."
            compile_ok = False
        except subprocess.TimeoutExpired:
            log = f"arduino-cli compile timed out after {BUILD_TIMEOUT_S}s"
            compile_ok = False

        with open(os.path.join(build_dir, "build_log.txt"), "w") as f:
            f.write(log)

        meta = {
            "build_id": build_id,
            "target": target,
            "fqbn": cfg["fqbn"],
            "revision": args.get("revision"),
            "based_on": args.get("based_on"),
            "created_ts": time.time(),
            "compile_ok": compile_ok,
        }
        _save_build_meta(target, build_id, meta)

        return _ok({
            "build_id": build_id,
            "target": target,
            "compile_ok": compile_ok,
            "ino_path": ino_path,
            "build_log_tail": log[-2000:],
        })


def firmware_get_build_log(args, **kw):
    target = args.get("target")
    build_id = args.get("build_id")
    if TARGETS.get(target) is None:
        return _error(f"unknown target {target!r}; known targets: {list(TARGETS)}")

    log_path = os.path.join(_build_dir(target, build_id), "build_log.txt")
    if not os.path.isfile(log_path):
        return _error(f"no build log for build_id {build_id!r} on target {target!r}")
    with open(log_path) as f:
        return _ok({"target": target, "build_id": build_id, "log": f.read()})


def _decode(stream):
    if isinstance(stream, bytes):
        return stream.decode(errors="replace")
    return stream or ""


def _upload_mega(cfg, port, build_dir, sketch_dir):
    """AVR boards (the Mega) auto-reset into their bootloader when avrdude
    opens the serial port (DTR toggling) - no physical action ever
    needed, so this is a single plain arduino-cli upload. Returns
    (ok, log, needs_button, interrupted) - same shape as _upload_teensy,
    needs_button/interrupted always False here."""
    proc = subprocess.run(
        [ARDUINO_CLI, "upload", "-p", port, "--fqbn", cfg["fqbn"], "--input-dir", build_dir, sketch_dir],
        capture_output=True, text=True, timeout=UPLOAD_TIMEOUT_S,
    )
    log = (proc.stdout or "") + (proc.stderr or "")
    return proc.returncode == 0, log, False, False


def _upload_teensy(build_dir, build_id):
    """-s asks a currently-running sketch to reboot itself into the
    bootloader (the actual software auto-reboot mechanism); -w then waits
    for the device to show up in bootloader mode rather than giving up
    immediately if it isn't already there - WITHOUT both flags,
    teensy_loader_cli exits right away when the board isn't already in
    bootloader mode, so the timeout below would never fire in the normal
    case and this would never reach the needs_physical_action path at
    all. -w's own wait is unbounded, so TEENSY_BUTTON_PROBE_TIMEOUT_S
    (via subprocess.run's own timeout) is what actually keeps this
    bounded.

    On timeout, the partial output is checked for "Programming"/"Booting"
    to distinguish two very different situations: nothing started yet
    (safe to ask for a button press and retry) versus a flash that was
    already underway when the timeout killed the process (NOT safe to
    casually retry - the device may be left in a half-written state)."""
    hex_path = _find_hex(build_dir, build_id)
    try:
        proc = subprocess.run(
            [TEENSY_LOADER_CLI, f"-mmcu={TEENSY_MCU}", "-s", "-w", "-v", hex_path],
            capture_output=True, text=True, timeout=TEENSY_BUTTON_PROBE_TIMEOUT_S,
        )
        log = (proc.stdout or "") + (proc.stderr or "")
        return proc.returncode == 0, log, False, False
    except subprocess.TimeoutExpired as e:
        log = _decode(e.stdout) + _decode(e.stderr)
        interrupted = "programming" in log.lower() or "booting" in log.lower()
        return False, log, not interrupted, interrupted


def firmware_upload(args, **kw):
    target = args.get("target")
    build_id = args.get("build_id")
    cfg = TARGETS.get(target)
    if cfg is None:
        return _error(f"unknown target {target!r}; known targets: {list(TARGETS)}")

    with _lock_for(target):
        meta = _load_build_meta(target, build_id)
        if meta is None:
            return _error(f"no such build_id {build_id!r} for target {target!r} - call firmware_build first")
        if not meta.get("compile_ok"):
            return _error(f"build {build_id!r} did not compile successfully - cannot upload; see firmware_get_build_log")

        build_dir = _build_dir(target, build_id)
        sketch_dir = os.path.join(build_dir, build_id)

        enter = _enter_maintenance(cfg)
        if "error" in enter:
            return _error(f"could not enter maintenance mode for {target!r}: {enter['error']}")

        port = enter.get("port") or _default_port(cfg)
        if not port:
            _exit_maintenance(cfg)
            return _error(f"no USB port known for target {target!r} - maintenance handshake didn't report one")

        try:
            if target == "teensy41":
                ok, log, needs_button, interrupted = _upload_teensy(build_dir, build_id)
            else:
                ok, log, needs_button, interrupted = _upload_mega(cfg, port, build_dir, sketch_dir)
        except FileNotFoundError as e:
            # Didn't even run - safe to hand the port straight back, nothing
            # was touched on the device.
            _exit_maintenance(cfg)
            return _error(f"uploader not found ({e}) - is it installed and on PATH?")
        except subprocess.TimeoutExpired:
            # Unknown device state mid-flash (Mega path only - teensy's own
            # timeout is handled inside _upload_teensy as needs_physical_action
            # or interrupted). Do NOT exit maintenance mode; a human or
            # firmware_restore needs to look at this first.
            return _error(f"upload timed out after {UPLOAD_TIMEOUT_S}s - {target!r} left in maintenance mode")

        if interrupted:
            # Flashing had already started when the probe window ran out -
            # a different, more dangerous situation than "still waiting":
            # the device may be left in a half-written state. Do NOT invite
            # a casual retry the way needs_physical_action does.
            return _error(
                f"upload for {target!r} appears to have been interrupted "
                f"mid-flash (timed out after programming had already "
                f"started) - left in maintenance mode on purpose; do not "
                f"retry blindly, consider firmware_restore. log: {log[-2000:]}"
            )

        if needs_button:
            # Leave maintenance mode engaged - the port stays released so a
            # retry can just try again once the button's been pressed, no
            # need to re-enter maintenance mode.
            return _ok({
                "target": target,
                "build_id": build_id,
                "port": port,
                "status": "needs_physical_action",
                "action_required": (
                    "Press the small white PROGRAM/RESET button on the Teensy "
                    "4.1 board now, then call firmware_upload again with the "
                    "same build_id - the USB port is still released, this is "
                    "safe to retry."
                ),
                "probe_log_tail": log[-1000:],
            })

        state = _load_state(target)
        state.setdefault("uploads", []).append({
            "build_id": build_id, "ts": time.time(), "port": port,
            "ok": ok,
        })
        _save_state(target, state)

        if not ok:
            # Leave maintenance mode engaged on purpose - don't resume
            # movement on a target whose flash just failed partway through.
            return _error(
                f"upload failed - {target!r} is still in maintenance mode; "
                f"log: {log[-2000:]}"
            )

        return _ok({
            "target": target,
            "build_id": build_id,
            "port": port,
            "status": "flashed - NOT yet verified, maintenance mode still engaged",
            "upload_log_tail": log[-2000:],
        })


def firmware_verify(args, **kw):
    target = args.get("target")
    build_id = args.get("build_id")
    cfg = TARGETS.get(target)
    if cfg is None:
        return _error(f"unknown target {target!r}; known targets: {list(TARGETS)}")

    with _lock_for(target):
        # Require build_id to actually exist AND have a successful upload
        # record on file BEFORE probing/marking it active - without this,
        # firmware_verify(target, build_id="anything") would happily
        # "verify" and activate a build_id that was never built or
        # uploaded at all, as long as the device just happens to respond
        # (which it will - it's still running whatever firmware was there
        # before, since nothing was actually flashed).
        if _load_build_meta(target, build_id) is None:
            return _error(f"no such build_id {build_id!r} for target {target!r} - nothing to verify")

        uploads = _load_state(target).get("uploads", [])
        if not any(u.get("build_id") == build_id and u.get("ok") for u in uploads):
            return _error(
                f"no successful upload record for build_id {build_id!r} on "
                f"target {target!r} - call firmware_upload first (a "
                f"needs_physical_action/interrupted/failed result doesn't count)"
            )

        try:
            alive = _probe_alive(target, cfg)
        except Exception as e:
            return _error(f"verify probe failed: {e} - {target!r} left in maintenance mode")

        if not alive:
            return _error(
                f"device did not respond after flashing build {build_id!r} - "
                f"{target!r} is left in maintenance mode on purpose; consider "
                f"firmware_restore rather than resuming movement blind"
            )

        state = _load_state(target)
        state["active_build_id"] = build_id
        state["last_verified_build_id"] = build_id
        _save_state(target, state)

        exit_result = _exit_maintenance(cfg)
        if "error" in exit_result:
            return _error(f"build {build_id!r} verified alive, but could not exit maintenance mode: {exit_result['error']}")

        return _ok({"target": target, "build_id": build_id, "alive": True, "maintenance_exited": True})


def firmware_restore(args, **kw):
    target = args.get("target")
    cfg = TARGETS.get(target)
    if cfg is None:
        return _error(f"unknown target {target!r}; known targets: {list(TARGETS)}")

    with _lock_for(target):
        state = _load_state(target)
        build_id = args.get("build_id") or state.get("last_verified_build_id")
        if not build_id:
            return _error(f"no build_id given and no last_verified_build_id recorded for {target!r}")

        if _load_build_meta(target, build_id) is None:
            return _error(f"no such build_id {build_id!r} for target {target!r}")

        upload_result = json.loads(firmware_upload({"target": target, "build_id": build_id}))
        if "error" in upload_result:
            return _error(f"restore upload failed: {upload_result['error']}")
        if upload_result.get("status") in ("needs_physical_action",):
            # Do NOT fall through to verify - nothing was actually flashed
            # yet, so verify would just be probing whatever firmware was
            # already running and (after the firmware_verify fix above)
            # would correctly refuse anyway, but surfacing the pending
            # status directly here is clearer than a confusing downstream
            # "no successful upload record" error.
            return _ok({"target": target, "restore_build_id": build_id, **upload_result})

        verify_result = json.loads(firmware_verify({"target": target, "build_id": build_id}))
        if "error" in verify_result:
            return _error(f"restore upload succeeded but verify failed: {verify_result['error']}")

        return _ok({"target": target, "restored_build_id": build_id, "verified": True})
