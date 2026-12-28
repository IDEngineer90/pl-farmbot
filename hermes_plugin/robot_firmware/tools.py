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
import queue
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
# board. An agent can't press that button, so teensy_loader_cli is run
# with -s -w (request a software reboot, then wait for the bootloader)
# directly (not through arduino-cli's upload recipe, which doesn't expose
# these flags).
#
# TWO SEPARATE deadlines, not one, because they bound genuinely different
# things: TEENSY_BUTTON_PROBE_TIMEOUT_S bounds "how long to wait for the
# board to show up in bootloader mode" (short - this is the window a
# human needs to be told to press the button), TEENSY_FLASH_TIMEOUT_S
# bounds "how long the actual flash+verify+boot may take" once
# programming has genuinely started (longer - killing a healthy in-
# progress write because a timer sized for 'still waiting' ran out part
# way through flashing would be worse than not timing out at all). A
# single combined timeout can't express this: if the board appeared
# right before the deadline, the uploader would start programming and
# then get killed mid-write by the same deadline. _upload_teensy
# implements this by streaming the subprocess's output and only
# resetting to the longer deadline once a bootloader-found/programming
# marker actually appears in it.
TEENSY_LOADER_CLI = os.environ.get("TEENSY_LOADER_CLI_PATH", "teensy_loader_cli")
TEENSY_MCU = "TEENSY41"
TEENSY_BUTTON_PROBE_TIMEOUT_S = 8
TEENSY_FLASH_TIMEOUT_S = 60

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
        "baud": 115200,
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
    bootloader mode. -w's own wait is unbounded, so this still needs an
    external bound.

    A single subprocess.run(timeout=...) can't express the right bound,
    though: TEENSY_BUTTON_PROBE_TIMEOUT_S is sized for "how long to wait
    for the bootloader to appear" (short), but that SAME deadline would
    also cut off "how long the actual flash may take" if the board
    showed up close to it - killing a healthy in-progress write, not a
    still-waiting one. So this streams the subprocess's output itself
    and only switches to the much longer TEENSY_FLASH_TIMEOUT_S once a
    marker (teensy_loader_cli prints something like "Found HalfKay
    Bootloader" / "Programming" once it actually starts writing) shows up
    in it - before that marker appears, the short deadline applies; after
    it, the long one does. Whichever deadline is active when it fires,
    the process is killed and `interrupted` reflects whether that marker
    had been seen yet (NOT safe to casually retry) versus not (safe to
    ask for a button press and retry)."""
    hex_path = _find_hex(build_dir, build_id)
    proc = subprocess.Popen(
        [TEENSY_LOADER_CLI, f"-mmcu={TEENSY_MCU}", "-s", "-w", "-v", hex_path],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1,
    )

    lines = []
    line_q = queue.Queue()

    def _reader():
        try:
            for line in proc.stdout:
                line_q.put(line)
        finally:
            line_q.put(None)  # sentinel: stdout closed, process has exited

    threading.Thread(target=_reader, daemon=True).start()

    flashing_started = False
    deadline = time.time() + TEENSY_BUTTON_PROBE_TIMEOUT_S

    while True:
        remaining = deadline - time.time()
        if remaining <= 0:
            try:
                proc.kill()
                proc.wait(timeout=5)
            except Exception:
                pass
            return False, "".join(lines), not flashing_started, flashing_started

        try:
            line = line_q.get(timeout=min(remaining, 0.5))
        except queue.Empty:
            continue

        if line is None:
            proc.wait()
            return proc.returncode == 0, "".join(lines), False, False

        lines.append(line)
        if not flashing_started and ("halfkay" in line.lower() or "programming" in line.lower()):
            flashing_started = True
            deadline = time.time() + TEENSY_FLASH_TIMEOUT_S


def _set_current_upload(target, build_id, status):
    """The SINGLE source of truth firmware_verify checks - not the
    `uploads` history list (which just accumulates every attempt ever
    made, historical successes included). Called the instant a new
    upload attempt actually begins (right before touching the device)
    and again with the final outcome, so a build_id's eligibility for
    verification is invalidated the moment ANY new attempt starts - for
    that build_id or any other - regardless of how that attempt turns
    out (including one that times out and never reaches a definite
    ok/failed outcome). Without this, firmware_verify checking "has this
    build_id EVER uploaded successfully" could accept a stale, no-longer-
    true record: upload A (ok) -> upload B (ok) -> verify(A) would
    wrongly pass using A's old record, and upload A (ok) -> re-upload A
    (fails) -> verify(A) would wrongly pass too, in both cases exiting
    maintenance mode on a device whose actual current state doesn't
    match."""
    state = _load_state(target)
    state["current_upload"] = {"build_id": build_id, "status": status, "ts": time.time()}
    _save_state(target, state)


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

        # Invalidate verification eligibility for THIS build_id (and
        # implicitly for whatever build_id's old "ok" record was
        # previously current) the instant the real attempt begins - every
        # exit path below updates this to its actual outcome, but if the
        # process dies/times out before any of them run, it's left at
        # "pending", which firmware_verify treats as not-ok, not as
        # "fall back to an old record".
        _set_current_upload(target, build_id, "pending")

        try:
            if target == "teensy41":
                ok, log, needs_button, interrupted = _upload_teensy(build_dir, build_id)
            else:
                ok, log, needs_button, interrupted = _upload_mega(cfg, port, build_dir, sketch_dir)
        except FileNotFoundError as e:
            # Didn't even run - safe to hand the port straight back, nothing
            # was touched on the device.
            _set_current_upload(target, build_id, "uploader_not_found")
            _exit_maintenance(cfg)
            return _error(f"uploader not found ({e}) - is it installed and on PATH?")
        except subprocess.TimeoutExpired:
            # Unknown device state mid-flash (Mega path only - teensy's own
            # timeout is handled inside _upload_teensy as needs_physical_action
            # or interrupted). Do NOT exit maintenance mode; a human or
            # firmware_restore needs to look at this first.
            _set_current_upload(target, build_id, "timeout")
            return _error(f"upload timed out after {UPLOAD_TIMEOUT_S}s - {target!r} left in maintenance mode")

        if interrupted:
            # Flashing had already started when the probe window ran out -
            # a different, more dangerous situation than "still waiting":
            # the device may be left in a half-written state. Do NOT invite
            # a casual retry the way needs_physical_action does.
            _set_current_upload(target, build_id, "interrupted")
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
            _set_current_upload(target, build_id, "needs_physical_action")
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
            _set_current_upload(target, build_id, "failed")
            return _error(
                f"upload failed - {target!r} is still in maintenance mode; "
                f"log: {log[-2000:]}"
            )

        _set_current_upload(target, build_id, "ok")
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
        # Require build_id to actually exist AND be the CURRENT upload
        # attempt's build_id with status "ok" - not just "has ever
        # uploaded successfully at some point in history". Checking the
        # uploads history list by build_id alone was wrong: upload A (ok)
        # -> upload B (ok) -> verify(A) would wrongly pass using A's old
        # record even though B is what's actually on the device now; and
        # upload A (ok) -> re-upload A (fails) -> verify(A) would also
        # wrongly pass, ignoring that the latest attempt at A specifically
        # failed. current_upload is the single record that gets
        # overwritten the instant ANY new attempt begins (see
        # _set_current_upload), so it can only match if this build_id was
        # the most recent attempt AND that attempt actually succeeded.
        if _load_build_meta(target, build_id) is None:
            return _error(f"no such build_id {build_id!r} for target {target!r} - nothing to verify")

        current = _load_state(target).get("current_upload")
        if not current or current.get("build_id") != build_id or current.get("status") != "ok":
            return _error(
                f"build_id {build_id!r} is not target {target!r}'s current "
                f"successful upload (current_upload={current}) - call "
                f"firmware_upload first; a needs_physical_action/interrupted/"
                f"failed/timeout result, or a later attempt at a different "
                f"build_id, both invalidate this"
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
