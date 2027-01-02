# tools.py - handler implementations for rover_control's tools.
#
# Two different wiring patterns, because the two subsystems are in
# different states:
#
#   - platform_* tools talk to PL3.7.py's local control bridge (see
#     start_control_listener() there) over loopback HTTP (POST /command),
#     since that file already holds the base Arduino's serial port open
#     for its whole run - this plugin must NOT open a second connection
#     to it. PL3.7.py's own execution loop (Tkinter mainloop, motor
#     control) runs independently of that HTTP server, which sits on its
#     own daemon thread - a slow tool call can't freeze manual steering.
#
#   - arm_*/gripper_* tools share ONE persistent AR4RobotV8/ARNano
#     connection each (_arm/_nano below, connected lazily, never closed
#     per call) - the opposite of what this comment used to say. A
#     connect-per-call design was tried first and is NOT safe: pyserial
#     doesn't set exclusive=True on POSIX, so two independent connections
#     to the same port (e.g. robot_stop firing while arm_move_joints is
#     still mid-move, waiting up to 120s for a reply) don't raise, they
#     silently share the wire - ARRobot.stop()'s own docstring says it's
#     "sent WITHOUT taking command_lock so it can interrupt a program
#     thread blocked waiting for an ack", which only works across threads
#     sharing ONE instance's locks, not across two separate connections.
#     One shared instance is what makes robot_stop/arm_stop actually able
#     to interrupt an in-flight move, as the vendored class intends.
#
# Every handler follows Hermes's contract: def handler(args, **kw) -> str,
# returns a JSON string, never raises - errors come back as {"error": "..."}.

import base64
import http.client
import json
import math
from functools import wraps
import os
from pathlib import Path
import hashlib
import sys
import threading
import time
import urllib.error
import urllib.request

_PROJECT_DIR = os.environ.get("ROVER_PROJECT_DIR")
if _PROJECT_DIR and _PROJECT_DIR not in sys.path:
    sys.path.insert(0, _PROJECT_DIR)

from ARrobots.ARrobot import ARNano          # noqa: E402
from ar4_v8_client import AR4RobotV8         # noqa: E402
from fault_log import log_fault              # noqa: E402

from .arm_state import ARM_STATE             # noqa: E402
from . import operator_store as ops

# Expected AR4 firmware version this whole project's AR4 v8.1 client
# code (ar4_v8_client.py, ar4_v8_defaults.json, this plugin) is written
# against - confirmed against the real firmware's FIRMWARE_VERSION
# constant (Annin-Robotics/ar4-hmi, tag v8.1). Override only if the
# Teensy is deliberately running a newer confirmed-compatible build.
ARM_EXPECTED_FIRMWARE_VERSION = os.environ.get("ARM_EXPECTED_FIRMWARE_VERSION", "8.1")

_LOGS_DIR = os.path.join(_PROJECT_DIR, "logs") if _PROJECT_DIR else "logs"
_ARM_INIT_LOG_PATH = os.path.join(_LOGS_DIR, "arm_initialization.log")


def _log_arm_init_event(record):
    # Never raises - a logging failure must not take down arm_initialize
    # itself. Mirrors fault_log.log_fault's own "never raises" stance.
    try:
        os.makedirs(_LOGS_DIR, exist_ok=True)
        with open(_ARM_INIT_LOG_PATH, "a") as f:
            f.write(json.dumps({"ts": time.time(), **record}, default=str) + "\n")
    except Exception:
        pass

TEENSY_PORT = "/dev/ttyACM0"
TEENSY_BAUD = 115200
NANO_PORT = "/dev/ttyUSB1"   # still TODO/unconfirmed - see planting_sequence.py's GRIPPER_PORT
NANO_BAUD = 9600

# One shared connection per device for this plugin process's whole life -
# see the header comment above for why connect-per-call was unsafe. The
# constructor's timeout is pyserial's low-level per-read timeout, separate
# from the 120s application-level reply-wait each move call already does
# via _wait_for_message()/command(); .stop() itself never waits for a
# reply at all (fire-and-forget send_json), so this value doesn't affect
# how fast arm_stop/robot_stop respond.
_arm = AR4RobotV8(port=TEENSY_PORT, baudrate=TEENSY_BAUD, timeout=120)
_nano = ARNano(port=NANO_PORT, baudrate=NANO_BAUD, timeout=2)
_nano_connect_lock = threading.Lock()

# Set by arm_enter_maintenance/arm_exit_maintenance (robot_firmware plugin's
# handshake before flashing new Teensy firmware). This is the single choke
# point every arm_* tool already passes through, so gating it here - rather
# than adding a check to each handler - makes the block unconditional: it's
# not possible to add a new arm_* tool later and forget the check.
#
# _arm_connect_lock guards BOTH the _ARM_MAINTENANCE flag and _arm.connect()/
# .disconnect() together, not just the connect call on its own - checking
# the flag and then separately taking the lock (as an earlier version of
# this file did) leaves a window where _ensure_arm_connected() passes the
# flag check, then arm_enter_maintenance() runs entirely (disconnects,
# sets the flag) on another thread, then the already-past-the-check caller
# reconnects anyway - reopening the USB port maintenance mode just
# reported released. One lock around the whole flag-check+connect (or
# flag-set+disconnect) sequence closes that window. RLock, not a plain
# Lock, because arm_exit_maintenance() calls _ensure_arm_connected() while
# already holding this lock.
_arm_connect_lock = threading.RLock()
_ARM_MAINTENANCE = False
_arm_transaction_lock = threading.RLock()
_arm_stop_generation = 0


def _arm_serial_transaction(handler):
    # Reject overlapping calls rather than queue a stale movement or let
    # two callers consume each other's serial replies. Stop deliberately
    # bypasses this lock; maintenance can still release the connection.
    @wraps(handler)
    def guarded(args, **kw):
        if not _arm_transaction_lock.acquire(blocking=False):
            return json.dumps({"success": False, "error": "ARM_BUSY",
                               "message": "another arm transaction is active; do not queue or retry motion automatically"})
        try:
            return handler(args, **kw)
        finally:
            _arm_transaction_lock.release()
    return guarded


def _control_action(handler):
    """Admission and serialization across cooperative Hermes processes.

    A held lease requires its token for every covered mutating tool, even
    old commands. Stops remain outside the lock and never require a token.
    """
    @wraps(handler)
    def guarded(args, **kw):
        try:
            with ops.action_lock():
                ops.authorize(args.get("control_token"))
                return handler(args, **kw)
        except ops.Busy as e:
            return _ok({"success": False, "error": "ARM_BUSY" if handler.__name__.startswith("arm_") else "ROBOT_BUSY", "message": str(e)})
        except Exception as e:
            return _error(str(e))
    return guarded


def _request_arm_stop():
    global _arm_stop_generation
    # The relative move takes this same (brief) lock at dispatch. An
    # operator stop between the read and send cancels that move.
    with _arm_connect_lock:
        _arm_stop_generation += 1
        _ensure_arm_connected()
        try:
            _arm.stop()
        finally:
            ARM_STATE.invalidate("arm stop requested; position/calibration validity must be re-established")


def _ensure_arm_connected():
    with _arm_connect_lock:
        if _ARM_MAINTENANCE:
            raise RuntimeError("arm is in maintenance mode (firmware upload in progress) - call arm_exit_maintenance first")
        if _arm.is_connected():
            return
        if not _arm.connect():
            log_fault("arm_comms", "could not connect to Teensy", port=TEENSY_PORT)
            ARM_STATE.note_disconnected("could not connect to Teensy")
            raise RuntimeError("could not connect to Teensy")
        # A FRESH connection was just made - note_connected() always lands
        # on CALIBRATION_REQUIRED (see its docstring), never READY, even
        # if this is a reconnect after a transient drop.
        ARM_STATE.note_connected()


def _ensure_nano_connected():
    if _nano.is_connected():
        return
    with _nano_connect_lock:
        if not _nano.is_connected() and not _nano.connect():
            raise RuntimeError("could not connect to Nano")


BRIDGE_HOST = "127.0.0.1"
BRIDGE_PORT = 8765
BRIDGE_TIMEOUT_S = 5.0

_DEFAULTS_PATH = os.path.join(_PROJECT_DIR, "ar4_v8_defaults.json") if _PROJECT_DIR else "ar4_v8_defaults.json"

# Moondream, via Ollama, runs on a separate machine (a laptop on the same
# network) - not on the Pi. OLLAMA_URL is that laptop's Ollama server, NOT
# the Pi-local HTTP bridge above. Override both with env vars rather than
# editing this file if the laptop's address or model name ever changes.
OLLAMA_URL = os.environ.get("OLLAMA_URL", "http://10.70.177.108:11434")
OLLAMA_MODEL = os.environ.get("OLLAMA_MODEL", "moondream")
OLLAMA_TIMEOUT_S = 120

# platform_describe_image only reads files PL3.7.py itself already wrote
# under these two directories - never an arbitrary path the agent names -
# so this tool can't be turned into a generic "read any file on the Pi"
# primitive. Mirrors PL3.7.py's own CAPTURES_DIR/HISTORY_DIR.
_CAPTURES_DIR = os.path.realpath(os.path.join(_PROJECT_DIR, "captures")) if _PROJECT_DIR else None
_HISTORY_DIR = os.path.realpath(os.path.join(_PROJECT_DIR, "history")) if _PROJECT_DIR else None


def _resolve_allowed_image_path(image_path):
    if not isinstance(image_path, str) or not image_path:
        raise ValueError("image_path is required")
    real = os.path.realpath(image_path)
    allowed = [d for d in (_CAPTURES_DIR, _HISTORY_DIR) if d]
    if not allowed or not any(real == d or real.startswith(d + os.sep) for d in allowed):
        raise ValueError(
            "image_path must be a color_image_path/depth_image_path from a "
            "platform_capture_image or robot_log_event result, not an "
            "arbitrary path"
        )
    if not os.path.isfile(real):
        raise ValueError(f"image file not found (may have expired/been evicted): {image_path}")
    return real


def _error(message):
    return json.dumps({"error": message})


def _ok(data):
    return json.dumps(data)


def _is_true(value):
    """Strict boolean check for safety-gate args like operator_confirmed
    - bool("false") is True in plain Python, so a value that arrives as
    the STRING "false" (e.g. if something upstream of this handler ever
    forwards tool arguments without enforcing the "boolean" schema type)
    must NOT be treated as confirmed. Only an actual True, or the exact
    string "true" (case-insensitive), counts."""
    if isinstance(value, bool):
        return value
    if isinstance(value, str):
        return value.strip().lower() == "true"
    return False


# ------------------------------------------------------------------
# Platform bridge client
# ------------------------------------------------------------------

def _bridge_call(command_dict):
    conn = http.client.HTTPConnection(BRIDGE_HOST, BRIDGE_PORT, timeout=BRIDGE_TIMEOUT_S)
    try:
        conn.request(
            "POST", "/command",
            body=json.dumps(command_dict),
            headers={"Content-Type": "application/json"},
        )
        raw = conn.getresponse().read()
        if not raw:
            raise RuntimeError("empty reply from PL3.7.py control bridge")
        return json.loads(raw)
    finally:
        conn.close()


def platform_get_status(args, **kw):
    try:
        return _ok(_bridge_call({"cmd": "get_status"}))
    except Exception as e:
        return _error(f"platform bridge unreachable: {e}")



def rtk_detour_assist(args, **kw):
    """Ask the locally authorized controller to stop and replan an active detour."""
    try:
        keys=("mission_id","run_id","current_index","event_seq","preferred_side")
        if not isinstance(args,dict) or set(args)!=set(keys):
            return _error("exact assist arguments required; read platform_get_status first")
        reply=_bridge_call({"cmd":"rtk_detour_assist",**{k:args[k] for k in keys}})
        if not isinstance(reply,dict) or reply.get("msg")!="rtk_detour_assist" or reply.get("accepted") is not True:
            return _error(str(reply.get("data","assist rejected")) if isinstance(reply,dict) else "invalid bridge response")
        return _ok(reply)
    except Exception as e:
        return _error(str(e))

def platform_get_gps(args, **kw):
    try:
        return _ok(_bridge_call_require_ack({"cmd":"get_gps"}))
    except Exception as exc:
        return _error(str(exc))


@_control_action
def platform_drive(args, **kw):
    try:
        reply = _bridge_call({
            "cmd": "drive",
            "dir": args["direction"],
            "duration": args.get("duration_s", 1.0),
        })
        return _ok(reply)
    except Exception as e:
        return _error(str(e))


@_control_action
def platform_drive_timed(args, **kw):
    try:
        reply = _bridge_call({
            "cmd": "drive_timed",
            "dir": args["direction"],
            "duration_s": args.get("duration_s", 1.0),
        })
        return _ok(reply)
    except Exception as e:
        return _error(str(e))


def platform_stop(args, **kw):
    try:
        return _ok(_bridge_call({"cmd": "stop"}))
    except Exception as e:
        return _error(str(e))


def _bridge_call_require_ack(command_dict):
    """Like _bridge_call, but raises if the bridge itself reports failure
    (reply["msg"] == "error" - its own error convention, separate from
    this plugin's {"error": ...} contract). platform_enter_maintenance/
    platform_exit_maintenance need this: robot_firmware's firmware_upload
    decides whether it's safe to start flashing based on whether entering
    maintenance mode actually succeeded, and a bridge-level failure that
    leaked through as a plain _ok(reply) (no "error" key at all) would
    silently look like success to that check."""
    reply = _bridge_call(command_dict)
    if reply.get("msg") == "error":
        raise RuntimeError(reply.get("data") or "bridge reported an error")
    return reply


def platform_enter_maintenance(args, **kw):
    # Relayed through to PL3.7.py's bridge - that process owns the actual
    # `arduino` serial handle, this plugin never has its own second
    # connection to it. See PL3.7.py's enter_maintenance()/exit_maintenance()
    # for what actually happens (stop, close the port, refuse drive/stop/
    # third_motor/set_precision until exit_maintenance).
    try:
        return _ok(_bridge_call_require_ack({"cmd": "enter_maintenance"}))
    except Exception as e:
        return _error(str(e))


def platform_exit_maintenance(args, **kw):
    try:
        return _ok(_bridge_call_require_ack({"cmd": "exit_maintenance"}))
    except Exception as e:
        return _error(str(e))


@_control_action
def platform_set_precision(args, **kw):
    try:
        return _ok(_bridge_call({"cmd": "set_precision", "on": bool(args["on"])}))
    except Exception as e:
        return _error(str(e))


@_control_action
def platform_third_motor(args, **kw):
    try:
        reply = _bridge_call({
            "cmd": "third_motor",
            "dir": args["direction"],
            "duration": args.get("duration_s", 1.0),
        })
        return _ok(reply)
    except Exception as e:
        return _error(str(e))


@_control_action
def platform_set_third_speed(args, **kw):
    try:
        return _ok(_bridge_call({"cmd": "set_third_speed", "speed": args["speed"]}))
    except Exception as e:
        return _error(str(e))


def platform_capture_image(args, **kw):
    try:
        return _ok(_bridge_call({"cmd": "capture_image"}))
    except Exception as e:
        return _error(str(e))


def platform_get_depth(args, **kw):
    try:
        return _ok(_bridge_call({
            "cmd": "get_depth",
            "capture_id": args["capture_id"],
            "x": args["x"],
            "y": args["y"],
        }))
    except Exception as e:
        return _error(str(e))


def platform_describe_image(args, **kw):
    # Deliberately does NOT open its own RealSense connection the way
    # camera_app.py's capture() does (import pyrealsense2, pipeline.start()
    # directly) - PL3.7.py already holds that camera open for its whole
    # run, behind its own camera_reconfig_lock. A second, independent
    # pipeline.start() from this process while PL3.7.py's is already
    # running would race it, the same class of problem the Teensy
    # connect-per-call bug was. Instead this reads the JPEG/PNG file
    # platform_capture_image already saved to disk - no PIL needed either
    # (just raw bytes -> base64), so it's unaffected by the _imaging/PIL
    # import error seen on the other camera plugin.
    try:
        image_path = args.get("image_path")
        if not image_path:
            # Independently callable - no prior platform_capture_image call
            # required. Captures a fresh color image through the same
            # bridge call platform_capture_image itself uses (so the same
            # camera_reconfig_lock/eviction rules apply - this isn't a
            # second, separate capture path).
            capture = _bridge_call({"cmd": "capture_image"})
            if capture.get("msg") == "error":
                return _error(f"capture failed: {capture.get('data')}")
            image_path = capture.get("color_image_path")

        image_path = _resolve_allowed_image_path(image_path)
        question = args.get("question") or "Describe the visible objects and scene briefly."
        if os.path.basename(image_path).startswith("depth_"):
            question = (
                "This is a false-color depth visualization (JET colormap) - "
                "not the real scene colors. Do not infer object colors from "
                "it, only relative distance (one end of the color range is "
                "near, the other is far). " + question
            )

        with open(image_path, "rb") as f:
            image_b64 = base64.b64encode(f.read()).decode("ascii")

        payload = json.dumps({
            "model": OLLAMA_MODEL,
            "stream": False,
            "keep_alive": "5m",
            "messages": [{"role": "user", "content": question, "images": [image_b64]}],
            "options": {"temperature": 0, "num_predict": 256},
        }).encode()

        request = urllib.request.Request(
            OLLAMA_URL.rstrip("/") + "/api/chat",
            data=payload,
            headers={"Content-Type": "application/json"},
        )
        try:
            with urllib.request.urlopen(request, timeout=OLLAMA_TIMEOUT_S) as resp:
                result = json.loads(resp.read())
        except urllib.error.HTTPError as e:
            return _error(f"Ollama/Moondream HTTP {e.code} - check OLLAMA_URL/OLLAMA_MODEL and that the laptop is reachable")
        except urllib.error.URLError as e:
            return _error(f"Ollama/Moondream unreachable at {OLLAMA_URL}: {e}")

        answer = (result.get("message") or {}).get("content")
        if not isinstance(answer, str) or not answer.strip():
            return _error("Moondream returned no description")

        return _ok({
            "image_path": image_path,
            "model": OLLAMA_MODEL,
            "description": answer,
        })
    except Exception as e:
        return _error(str(e))


def _mission_reply(command):
    """Never present a bridge-level mission error as a successful action."""
    try:
        result=_bridge_call(command)
        if not isinstance(result,dict) or result.get("msg")!="mission_progress":
            return _error(str(result.get("data","mission request rejected")) if isinstance(result,dict) else "invalid mission reply")
        return _ok(result)
    except Exception as exc:
        return _error(str(exc))


@_control_action
def mission_create(args, **kw):
    command={"cmd":"mission_create","tasks":args["tasks"]}
    if "expected_mission_id" in args:
        command["expected_mission_id"]=args["expected_mission_id"]
    return _mission_reply(command)


@_control_action
def _mission_start_legacy(args, **kw):
    return _mission_reply({"cmd":"mission_start"})


def mission_start(args, **kw):
    # Locally authorized RTK start acquires the PL action lock itself.
    # Taking a second lock in this process would block physical activation.
    if "mission_id" in args:
        return _mission_reply({"cmd":"mission_start","mission_id":args["mission_id"]})
    return _mission_start_legacy(args,**kw)


def mission_pause(args, **kw):
    command={"cmd":"mission_pause"}
    if "mission_id" in args:
        command["mission_id"]=args["mission_id"]
    return _mission_reply(command)


@_control_action
def _mission_resume_legacy(args, **kw):
    return _mission_reply({"cmd":"mission_resume"})


def mission_resume(args, **kw):
    if "mission_id" in args:
        return _mission_reply({"cmd":"mission_resume","mission_id":args["mission_id"]})
    return _mission_resume_legacy(args,**kw)


def mission_cancel(args, **kw):
    command={"cmd":"mission_cancel"}
    if "mission_id" in args:
        command["mission_id"]=args["mission_id"]
    return _mission_reply(command)


@_control_action
def mission_delete(args, **kw):
    return _mission_reply({"cmd":"mission_delete","mission_id":args["mission_id"],
                           "confirm_delete":args.get("confirm_delete") is True})


def mission_get_progress(args, **kw):
    try:
        return _ok(_bridge_call({"cmd": "mission_get_progress"}))
    except Exception as e:
        return _error(str(e))


@_control_action
def mission_start_current_task(args, **kw):
    try:
        return _ok(_bridge_call({"cmd": "mission_start_current_task"}))
    except Exception as e:
        return _error(str(e))


@_control_action
def mission_complete_task(args, **kw):
    try:
        return _ok(_bridge_call({
            "cmd": "mission_complete_task",
            "outcome": args["outcome"],
            "notes": args.get("notes"),
            "capture_id": args.get("capture_id"),
        }))
    except Exception as e:
        return _error(str(e))


@_control_action
def mission_reset(args, **kw):
    try:
        return _ok(_bridge_call({"cmd": "mission_reset"}))
    except Exception as e:
        return _error(str(e))


def robot_log_event(args, **kw):
    try:
        return _ok(_bridge_call({
            "cmd": "log_event",
            "task": args["task"],
            "outcome": args["outcome"],
            "notes": args.get("notes"),
            "capture_id": args.get("capture_id"),
        }))
    except Exception as e:
        return _error(str(e))


def robot_stop(args, **kw):
    # Combines platform_stop + arm_stop into one call - deliberately
    # tries both and reports both results even if one fails, rather than
    # stopping at the first error, since the whole point is "stop
    # whatever is moving, don't leave the other subsystem running
    # because the first stop call had a problem."
    result = {}
    try:
        reply = _bridge_call({"cmd": "stop_all"})
        if reply.get("msg") != "ack":
            # Old bridge may not have stop_all yet. Still request wheel
            # stop rather than giving up, but never claim auxiliary stop.
            result["platform"] = {"wheel_stop": _bridge_call({"cmd": "stop"}),
                                  "auxiliary_stop": "unconfirmed; update PL3.7.py"}
        else:
            result["platform"] = reply
    except Exception as e:
        result["platform"] = {"error": str(e)}

    try:
        _request_arm_stop()
        result["arm"] = {"status": "stop sent"}
    except Exception as e:
        result["arm"] = {"error": str(e)}

    return _ok(result)


# ------------------------------------------------------------------
# Arm joint-limit bounds (loaded once; see ar4_v8_defaults.json's own
# _CONFLICTS_NEEDING_YOUR_CONFIRMATION notes - J1NegLim in particular is
# flagged there as not yet bench-confirmed)
# ------------------------------------------------------------------

def _load_joint_limits():
    try:
        with open(_DEFAULTS_PATH) as f:
            cfg = json.load(f)
        return [(float(cfg[f"J{i}NegLim"]), float(cfg[f"J{i}PosLim"])) for i in range(1, 7)]
    except Exception:
        return None  # bounds-checking degrades to "skip" rather than crash the plugin


_JOINT_LIMITS = _load_joint_limits()


def _joints_within_limits(joints):
    if _JOINT_LIMITS is None:
        return True, None
    for i, (angle, (neg_lim, pos_lim)) in enumerate(zip(joints, _JOINT_LIMITS), start=1):
        if angle < -neg_lim or angle > pos_lim:
            return False, f"J{i}={angle} outside limits [-{neg_lim}, {pos_lim}]"
    return True, None


# ------------------------------------------------------------------
# External axis (J7/J8/J9) bounds - these are one-ended rails homed at
# 0, so there's only an upper bound (axisLimPos == config_ext_axis's
# "length" value), not a +/- pair like J1-J6. ar4_v8_defaults.json's own
# _CONFLICTS_NEEDING_YOUR_CONFIRMATION flags J9length as not yet
# bench-confirmed against the physical rail - treat this as a loose
# sanity bound, same spirit as arm_move_cartesian's reach check, not an
# exact one.
# ------------------------------------------------------------------

def _load_ext_axis_limits():
    try:
        with open(_DEFAULTS_PATH) as f:
            cfg = json.load(f)
        payload = cfg["_ext_axis_config_ext_axis_command"]["payload"]
        return {axis: float(payload[f"j{axis}"][0]) for axis in (7, 8, 9)}
    except Exception:
        return None  # bounds-checking degrades to "skip" rather than crash the plugin


_EXT_AXIS_LIMITS = _load_ext_axis_limits()


def _ext_axes_within_limits(j7, j8, j9):
    if _EXT_AXIS_LIMITS is None:
        return True, None
    for axis, value in zip((7, 8, 9), (j7, j8, j9)):
        limit = _EXT_AXIS_LIMITS[axis]
        if value < 0 or value > limit:
            return False, f"J{axis}={value} outside limits [0, {limit}]"
    return True, None


# ------------------------------------------------------------------
# Arm / gripper tools - short-lived connection per call
# ------------------------------------------------------------------

@_arm_serial_transaction
def arm_get_pose(args, **kw):
    try:
        _ensure_arm_connected()
        return _ok({"pose": _arm.get_pose()})
    except Exception as e:
        return _error(str(e))


@_arm_serial_transaction
def arm_get_joints(args, **kw):
    try:
        _ensure_arm_connected()
        return _ok({"joints": _arm.get_joints()})
    except Exception as e:
        return _error(str(e))


@_control_action
@_arm_serial_transaction
def arm_move_joints(args, **kw):
    joints = args["joints"]
    if len(joints) != 6:
        return _error("joints must have exactly 6 values")

    ok, reason = _joints_within_limits(joints)
    if not ok:
        return _error(f"rejected, not clamped: {reason}")

    try:
        # Connect FIRST, then check readiness - checking readiness before
        # connecting let a stale READY state (from before an undetected
        # disconnect) survive long enough to approve a move that
        # _ensure_arm_connected()'s own reconnect was about to invalidate
        # out from under it. Connecting first means any invalidation it
        # triggers is already reflected by the time this checks.
        _ensure_arm_connected()
        rejection = ARM_STATE.require_ready_for_axes(range(1, 7))
        if rejection is not None:
            return json.dumps(rejection)
        result = _arm.move_joints(joints, speed=args.get("speed", 25))
        if result is None:
            ARM_STATE.invalidate("arm_move_joints timed out waiting for move result")
            return _error("timed out waiting for move result")
        ARM_STATE.observe_reply(result)
        if result.get("msg") == "error":
            ARM_STATE.invalidate(f"arm_move_joints firmware error: {result}")
        return _ok(result)
    except Exception as e:
        ARM_STATE.invalidate(f"arm_move_joints failed: {e}")
        return _error(str(e))


def _finite_number(value):
    try:
        return type(value) in (int, float) and math.isfinite(value)
    except OverflowError:
        return False


def _relative_position(reply):
    """Validate the complete v8.1 position reply, including stop flags."""
    if not isinstance(reply, dict) or reply.get("msg") != "robot_pos":
        raise ValueError(f"no valid robot_pos reply: {reply!r}")
    flag = reply.get("flag")
    if not isinstance(flag, str):
        raise ValueError("position reply missing a valid firmware flag")
    if ARM_STATE.observe_reply(reply):
        raise ValueError(f"firmware stop/fault: {flag}")
    if flag not in ("", "EC000000"):
        ARM_STATE.enter_fault(f"unexpected firmware flag: {flag}")
        raise ValueError(f"unexpected firmware flag: {flag}")
    joints, pose = reply.get("j"), reply.get("pose")
    if not isinstance(joints, list) or len(joints) != 6 or not all(map(_finite_number, joints)):
        raise ValueError("expected six finite joint angles in degrees")
    if not isinstance(pose, list) or len(pose) != 9 or not all(map(_finite_number, pose)):
        raise ValueError("expected nine finite pose values (including J7-J9)")
    return list(joints), list(pose[6:9])


@_control_action
@_arm_serial_transaction
def arm_move_joint_relative(args, **kw):
    """Move one J1-J6 by signed degrees using a single live snapshot."""
    return _move_one_joint(args, relative=True)


@_control_action
@_arm_serial_transaction
def arm_move_joint_absolute(args, **kw):
    """Set one J1-J6 to an absolute angle, holding all other axes."""
    return _move_one_joint(args, relative=False)


def _move_one_joint(args, relative):
    joint, degrees, speed = args.get("joint"), args.get("degrees"), args.get("speed", 5)
    if type(joint) is not int or not 1 <= joint <= 6:
        return _error("joint must be an integer from 1 to 6 (J1-J6)")
    if not _finite_number(degrees) or (relative and degrees == 0):
        return _error("degrees must be finite (nonzero for relative movement)")
    if not _finite_number(speed) or not 1 <= speed <= 100:
        return _error("speed must be a finite percentage from 1 to 100")
    # Relative moves must fail closed when any configured limit is absent
    # or malformed. Unlike the older absolute helpers, never skip bounds.
    limits = _JOINT_LIMITS
    ext_limits = _EXT_AXIS_LIMITS
    if (not limits or len(limits) != 6 or
            any(not _finite_number(v) or v <= 0 for pair in limits for v in pair) or
            not ext_limits or set(ext_limits) != {7, 8, 9} or
            any(not _finite_number(v) or v <= 0 for v in ext_limits.values())):
        return _error("valid configured J1-J9 limits are required; refusing motion")

    try:
        with _arm_connect_lock:
            _ensure_arm_connected()
            # Firmware commands contain nine targets, even when only one
            # changes. Require a valid reference for every held axis.
            rejection = ARM_STATE.require_ready_for_axes(range(1, 10))
            if rejection is not None:
                return json.dumps(rejection)
            stop_generation = _arm_stop_generation

        before, ext = _relative_position(_arm.get_position())
        ok, reason = _joints_within_limits(before)
        if not ok:
            raise ValueError(f"starting position outside configured limits: {reason}")
        ok, reason = _ext_axes_within_limits(*ext)
        if not ok:
            raise ValueError(f"starting position outside configured limits: {reason}")

        target = list(before)
        target[joint - 1] = before[joint - 1] + degrees if relative else degrees
        if not all(map(_finite_number, target)):
            return _error("target is not finite")
        ok, reason = _joints_within_limits(target)
        if not ok:
            return _error(f"rejected, not clamped: {reason}")

        with _arm_connect_lock:
            if _arm_stop_generation != stop_generation or _ARM_MAINTENANCE:
                return _error("stop or maintenance requested; single-joint move cancelled before dispatch")
            if not _arm.is_connected():
                ARM_STATE.note_disconnected("disconnected before single-joint move")
                return _error("arm disconnected before single-joint move")
            rejection = ARM_STATE.require_ready_for_axes(range(1, 10))
            if rejection is not None:
                return json.dumps(rejection)
            _arm.send_joint_targets(target, ext, speed=speed)

        # Do not hold the connection lock while waiting for the firmware;
        # a stop must remain callable here. Never automatically retry.
        reply = _arm.wait_joint_targets()
        after, ext_after = _relative_position(reply)
        with _arm_connect_lock:
            if (_arm_stop_generation != stop_generation or _ARM_MAINTENANCE
                    or not _arm.is_connected() or ARM_STATE.get() != "READY"):
                ARM_STATE.invalidate("single-joint move interrupted or controller state changed")
                return _error("single-joint move interrupted; verify controller state before further motion")
        # Report firmware position, not independently measured motion.
        # Allow for step quantization and firmware's decimal serialization,
        # but treat a material discrepancy as an uncertain move, not an
        # invitation to retry or command a corrective movement.
        if (any(abs(a - b) > 0.1 for a, b in zip(after, target)) or
                any(abs(a - b) > 0.02 for a, b in zip(ext_after, ext))):
            ARM_STATE.invalidate("relative move reported position differs from target")
            return _ok({"success": False, "error": "POSITION_MISMATCH",
                        "joint": joint, "target_degrees": target[joint - 1],
                        "reported_degrees": after[joint - 1],
                        "reported_joints": after, "reported_ext_axes": ext_after,
                        "movement_allowed": False})
        return _ok({"success": True, "joint": joint, "delta_degrees": target[joint - 1] - before[joint - 1],
                    "before_degrees": before[joint - 1],
                    "target_degrees": target[joint - 1],
                    "reported_degrees": after[joint - 1], "speed_percent": speed,
                    "reported_joints": after, "reported_ext_axes": ext_after,
                    "position_source": "firmware_reported (open-loop joints use step counts)"})
    except Exception as e:
        ARM_STATE.invalidate(f"single-joint move failed: {e}")
        return _error(f"single-joint move refused or incomplete: {e}; no automatic retry")


@_control_action
@_arm_serial_transaction
def arm_move_cartesian(args, **kw):
    # Loose reach sanity-check only (sum of DH link lengths from
    # ar4_v8_defaults.json: d1+a2+a3+d4+a6 ~= 169.77+64.2+305+222.63+41 =
    # ~802mm max straight-line reach from the base) - NOT exact
    # reachability. The firmware's own kinematic-error reporting is the
    # real check; this just rejects obviously-absurd requests early.
    x, y, z = args["x"], args["y"], args["z"]
    reach = (x**2 + y**2 + z**2) ** 0.5
    if reach > 900:
        return _error(f"rejected: distance from base ({reach:.0f}mm) exceeds a loose ~900mm sanity bound")

    try:
        _ensure_arm_connected()  # see arm_move_joints - connect before checking readiness
        rejection = ARM_STATE.require_ready_for_axes(range(1, 7))
        if rejection is not None:
            return json.dumps(rejection)
        result = _arm.move_cartesian(
            x, y, z, args["rx"], args["ry"], args["rz"], speed=args.get("speed", 25)
        )
        if result is None:
            ARM_STATE.invalidate("arm_move_cartesian timed out waiting for move result")
            return _error("timed out waiting for move result")
        ARM_STATE.observe_reply(result)
        if result.get("msg") == "error":
            ARM_STATE.invalidate(f"arm_move_cartesian firmware error: {result}")
        return _ok(result)
    except Exception as e:
        ARM_STATE.invalidate(f"arm_move_cartesian failed: {e}")
        return _error(str(e))


@_arm_serial_transaction
def arm_get_ext_axes(args, **kw):
    try:
        _ensure_arm_connected()
        return _ok({"ext_axes": _arm.get_ext_axes()})
    except Exception as e:
        return _error(str(e))


@_control_action
@_arm_serial_transaction
def arm_move_ext_axes(args, **kw):
    j7, j8, j9 = args.get("j7"), args.get("j8"), args.get("j9")
    if j7 is None and j8 is None and j9 is None:
        return _error("at least one of j7/j8/j9 is required")

    try:
        _ensure_arm_connected()  # see arm_move_joints - connect before checking readiness
        rejection = ARM_STATE.require_ready_for_axes((7, 8, 9))
        if rejection is not None:
            return json.dumps(rejection)
        # NOT "or [0, 0, 0]" - see ar4_v8_client.py's get_ext_axes()
        # docstring: that fallback used to be the ALWAYS-taken path and
        # would silently drive whichever axis was left unspecified back
        # to 0. Reject instead if the current position can't be read.
        current = _arm.get_ext_axes()
        if current is None:
            return _error("could not read current external-axis position - refusing to move")
        j7 = current[0] if j7 is None else j7
        j8 = current[1] if j8 is None else j8
        j9 = current[2] if j9 is None else j9

        ok, reason = _ext_axes_within_limits(j7, j8, j9)
        if not ok:
            return _error(f"rejected, not clamped: {reason}")

        result = _arm.move_ext_axes(j7, j8, j9, speed=args.get("speed", 25))
        if result is None:
            ARM_STATE.invalidate("arm_move_ext_axes completion unconfirmed; serial recovery required")
            return _ok({"success": False, "error": "ARM_MOTION_COMPLETION_UNCONFIRMED",
                        "movement_allowed": False, "retry_allowed": False,
                        "required_action": "operator_inspect_then_non_motion_initialization",
                        "message": "Do not retry or home. Verify physical standstill, inspect the robot, "
                                   "then request arm_initialize(operator_confirmed=false) only."})
        stopped = ARM_STATE.observe_reply(result)
        if stopped or result.get("flag") or result.get("msg") == "error":
            ARM_STATE.invalidate(f"arm_move_ext_axes firmware stop/error: {result}")
            return _ok({"success": False, "error": "ARM_EXT_AXIS_STOP_OR_ERROR",
                        "movement_allowed": False, "retry_allowed": False,
                        "reply": result, "message": "Inspect the robot; do not retry or automatically home."})
        return _ok(result)
    except Exception as e:
        ARM_STATE.invalidate(f"arm_move_ext_axes failed: {e}")
        return _error(str(e))


@_arm_serial_transaction
def arm_get_status(args, **kw):
    status = ARM_STATE.snapshot()
    status["connected"] = _arm.is_connected()
    if status["connected"]:
        try:
            status["joints"] = _arm.get_joints()
        except Exception as e:
            status["joints"] = None
            status["joints_error"] = str(e)
        try:
            status["ext_axes"] = _arm.get_ext_axes()
        except Exception as e:
            status["ext_axes"] = None
            status["ext_axes_error"] = str(e)
        try:
            status["pose"] = _arm.get_pose()
        except Exception as e:
            status["pose"] = None
            status["pose_error"] = str(e)
    else:
        status["joints"] = status["ext_axes"] = status["pose"] = None
    return _ok(status)


@_control_action
@_arm_serial_transaction
def arm_initialize(args, **kw):
    """
    Steps 1-6 of the mandatory init/calibration sequence. Idempotent in
    its first half: calling this with operator_confirmed left false does
    connect + hello()-validate + update_params + config_ext_axis + the
    J1-J6 limit-switch read, then stops and reports back WITHOUT moving
    anything - call it again with operator_confirmed=true once a human
    has confirmed the workspace is clear to actually run calibration
    (which drives every joint to its limit switches). There's no
    console to type "yes" into the way ar4_v8_bringup.py's bench script
    has - operator_confirmed is that same gate, as a tool argument the
    calling agent must be explicitly told to pass.
    """
    operator_confirmed = _is_true(args.get("operator_confirmed", False))
    include_ext_axes = bool(args.get("include_ext_axes", True))
    if operator_confirmed and (getattr(_arm, "serial_sync_required", False)
                               or getattr(_arm, "serial_prepare_required", False)):
        return _error("ARM_SERIAL_RECOVERY_REQUIRED: inspect the stationary robot and complete "
                      "arm_initialize(operator_confirmed=false) before requesting new operator approval")
    _log_arm_init_event({"event": "arm_initialize_start", "operator_confirmed": operator_confirmed})

    # Step 1: connect + hello()
    try:
        _ensure_arm_connected()
    except Exception as e:
        _log_arm_init_event({"event": "connect_failed", "error": str(e)})
        return _error(f"could not connect: {e}")

    ARM_STATE.advance("INITIALIZING")
    try:
        hello = _arm.hello()
    except Exception as e:
        ARM_STATE.enter_fault(f"hello() raised: {e}")
        _log_arm_init_event({"event": "hello_failed", "error": str(e)})
        return _error(f"hello() failed: {e}")

    if not isinstance(hello, dict) or not hello:
        ARM_STATE.enter_fault("hello() returned no/invalid response")
        _log_arm_init_event({"event": "hello_invalid", "reply": hello})
        return _error("hello() returned no/invalid response - is the Teensy running the v8.1 JSON firmware?")

    _log_arm_init_event({"event": "hello", "reply": hello})
    if not isinstance(hello.get("FirmwareVersion"), str):
        ARM_STATE.enter_fault("unexpected AR4 identity response; serial synchronization required")
        _log_arm_init_event({"event": "hello_wrong_type", "reply": hello})
        return _error("unexpected AR4 identity response; inspect serial synchronization, not firmware version")
    ARM_STATE.set_firmware_info(hello)

    firmware_version = hello.get("FirmwareVersion")
    if firmware_version != ARM_EXPECTED_FIRMWARE_VERSION:
        ARM_STATE.enter_fault(f"unexpected FirmwareVersion {firmware_version!r}")
        _log_arm_init_event({"event": "firmware_version_mismatch", "got": firmware_version})
        return _error(
            f"expected FirmwareVersion {ARM_EXPECTED_FIRMWARE_VERSION!r}, got {firmware_version!r} - "
            "this project's AR4 client code is written against v8.1; set "
            "ARM_EXPECTED_FIRMWARE_VERSION if this is a deliberate, confirmed-compatible upgrade"
        )

    if operator_confirmed and getattr(_arm, "serial_prepare_required", False):
        ARM_STATE.invalidate("delayed serial reply during confirmed initialization; non-motion preparation required")
        return _error("ARM_SERIAL_RECOVERY_REQUIRED: inspect robot and complete "
                      "arm_initialize(operator_confirmed=false); obtain fresh human confirmation")
    if not hello.get("Configured"):
        ARM_STATE.enter_fault("robot reports Configured=false")
        _log_arm_init_event({"event": "not_configured", "reply": hello})
        return _error("robot reports Configured=false (no RobotModel/RobotVersion set in EEPROM) - set_robot_id first")

    if not hello.get("RobotModel"):
        ARM_STATE.enter_fault("robot reports an empty RobotModel")
        _log_arm_init_event({"event": "no_robot_model", "reply": hello})
        return _error("robot reports an empty RobotModel despite Configured=true - treating as unverified")

    # Step 2: load parameters - abort before any motion if this fails
    try:
        params_result = _arm.update_params(config_file=_DEFAULTS_PATH)
    except Exception as e:
        ARM_STATE.enter_fault(f"update_params() raised: {e}")
        _log_arm_init_event({"event": "update_params_failed", "error": str(e)})
        return _error(f"update_params() failed: {e}")

    _log_arm_init_event({"event": "update_params", "reply": params_result})
    if params_result != "PARAMETERS_UPDATED":
        ARM_STATE.enter_fault(f"update_params() did not confirm: {params_result}")
        return _error(f"parameter load failed, aborting before any motion: {params_result}")

    # This is a host policy, not firmware readback: v8.1 consumes loop_mode
    # on each motion command. Surface it so an operator can verify init.
    encoder_loop_mode = _arm.encoder_loop_mode
    _log_arm_init_event({"event": "encoder_loop_mode_configured",
                         "encoder_loop_mode": encoder_loop_mode,
                         "position_feedback": "step_count_only" if encoder_loop_mode == "111111" else "configured_per_joint"})
    ARM_STATE.advance("PARAMETERS_LOADED")

    # Step 3: configure external axes
    try:
        with open(_DEFAULTS_PATH) as f:
            ext_payload = json.load(f)["_ext_axis_config_ext_axis_command"]["payload"]
        ext_result = _arm.config_ext_axis(ext_payload["j7"], ext_payload["j8"], ext_payload["j9"])
    except Exception as e:
        ARM_STATE.enter_fault(f"config_ext_axis() raised: {e}")
        _log_arm_init_event({"event": "config_ext_axis_failed", "error": str(e)})
        return _error(f"config_ext_axis() failed: {e}")

    _log_arm_init_event({"event": "config_ext_axis", "reply": ext_result})
    if not ext_result.get("ok"):
        ARM_STATE.enter_fault(f"config_ext_axis() did not confirm: {ext_result}")
        return _error(f"external-axis configuration did not confirm: {ext_result}")

    # Step 4: pre-calibration checks. test_limit_switches only covers
    # J1-J6 on this firmware (confirmed against source, see
    # ar4_v8_client.py's test_limit_switches() docstring) - J7/J8/J9
    # have no equivalent pre-check; they're verified by the calibration/
    # zero pass itself in step 5, not here.
    try:
        limit_switches = _arm.test_limit_switches()
    except Exception as e:
        ARM_STATE.enter_fault(f"test_limit_switches() raised: {e}")
        _log_arm_init_event({"event": "test_limit_switches_failed", "error": str(e)})
        return _error(f"test_limit_switches() failed, aborting before any motion: {e}")
    if not limit_switches:
        ARM_STATE.enter_fault("test_limit_switches() returned no response")
        _log_arm_init_event({"event": "test_limit_switches_empty"})
        return _error("test_limit_switches() returned no response, aborting before any motion")
    _log_arm_init_event({"event": "test_limit_switches", "reply": limit_switches})

    try:
        platform_status = _bridge_call({"cmd": "get_status"})
    except Exception as e:
        platform_status = {"error": str(e)}
    _log_arm_init_event({
        "event": "platform_status_snapshot", "reply": platform_status,
        "note": "best-effort context only - PL3.7.py does not publish a "
                "live is-currently-moving flag, so this cannot be used as "
                "a hard stationary check",
    })

    if not operator_confirmed:
        prepared = getattr(_arm, "mark_serial_prepared", None)
        if prepared is not None:
            prepared()
        ARM_STATE.advance("CALIBRATION_REQUIRED")
        _log_arm_init_event({"event": "awaiting_operator_confirmation"})
        return _ok({
            "state": ARM_STATE.get(),
            "firmware": hello,
            "parameters_loaded": True,
            "encoder_loop_mode": encoder_loop_mode,
            "external_axes_configured": True,
            "limit_switch_test_j1_j6": limit_switches,
            "platform_status": platform_status,
            "message": (
                "Parameters and external axes loaded; nothing has moved yet. "
                "Physical calibration drives every joint to its limit "
                "switches next. Confirm the workspace is clear, the platform "
                "is stationary, and an operator is authorizing this, then "
                "call arm_initialize again with operator_confirmed=true."
            ),
        })

    # Step 5: ordered calibration - reuses home_robot()'s existing,
    # collision-safe staged order (J9, then J7+J8, then J2 alone, then
    # J1+J3+J4+J5+J6 with the 12 degree J1 offset).
    ARM_STATE.advance("CALIBRATING")
    calib_start = time.time()
    _log_arm_init_event({"event": "calibration_start", "include_ext_axes": include_ext_axes})
    try:
        stages = _arm.home_robot(include_ext_axes=include_ext_axes)
    except Exception as e:
        ARM_STATE.enter_fault(f"home_robot() raised: {e}")
        _log_arm_init_event({"event": "calibration_exception", "error": str(e)})
        return _error(f"calibration failed: {e}")

    stop_detected = ARM_STATE.observe_replies(stages)
    _log_arm_init_event({
        "event": "calibration_stages", "stages": stages,
        "duration_s": time.time() - calib_start,
    })

    last = stages[-1] if stages else None
    if stop_detected:
        fault = ARM_STATE.snapshot().get("fault")
        _log_arm_init_event({"event": "calibration_stop_flag", "state": ARM_STATE.get(), "fault": fault})
        return _error(f"calibration halted: {fault}")
    if last is None or last["reply"] is None:
        stage_name = last["stage"] if last else "none"
        ARM_STATE.enter_fault(f"calibration timed out at stage '{stage_name}'")
        _log_arm_init_event({"event": "calibration_timeout", "stage": stage_name})
        return _error(f"calibration timed out at stage '{stage_name}' - {len(stages)} stage(s) ran")
    if last["reply"].get("msg") == "error":
        ARM_STATE.enter_fault(f"calibration failed at stage '{last['stage']}': {last['reply']}")
        _log_arm_init_event({"event": "calibration_failed", "stage": last["stage"], "reply": last["reply"]})
        return _error(f"calibration stopped at stage '{last['stage']}': {last['reply']}")

    calibrated_axes = list(range(1, 10)) if include_ext_axes else [1, 2, 3, 4, 5, 6]
    ARM_STATE.mark_calibrated(calibrated_axes)

    # Only now that calibration actually succeeded - zeroing before a
    # confirmed-good calibration pass would record a bogus reference.
    if include_ext_axes:
        for label, zero_fn in (("j7", _arm.zero_j7), ("j8", _arm.zero_j8), ("j9", _arm.zero_j9)):
            try:
                zero_reply = zero_fn()
            except Exception as e:
                ARM_STATE.enter_fault(f"zero_{label}() raised: {e}")
                _log_arm_init_event({"event": f"zero_{label}_failed", "error": str(e)})
                return _error(f"zeroing {label} failed: {e}")
            _log_arm_init_event({"event": f"zero_{label}", "reply": zero_reply})
            if ARM_STATE.observe_reply(zero_reply):
                fault = ARM_STATE.snapshot().get("fault")
                _log_arm_init_event({"event": f"zero_{label}_stop_flag", "fault": fault})
                return _error(f"zeroing {label} halted: {fault}")
            if zero_reply is None or (isinstance(zero_reply, dict) and zero_reply.get("msg") == "error"):
                ARM_STATE.enter_fault(f"zero_{label}() did not confirm: {zero_reply}")
                _log_arm_init_event({"event": f"zero_{label}_not_confirmed", "reply": zero_reply})
                return _error(f"zeroing {label} did not confirm: {zero_reply}")

    # Step 6: verify
    ARM_STATE.advance("VERIFYING")
    try:
        joints = _arm.get_joints()
        ext_axes = _arm.get_ext_axes() if include_ext_axes else None
        pose = _arm.get_pose()
    except Exception as e:
        ARM_STATE.enter_fault(f"post-calibration position read raised: {e}")
        _log_arm_init_event({"event": "verify_exception", "error": str(e)})
        return _error(f"could not verify position after calibration: {e}")

    if joints is None or len(joints) < 6 or pose is None or (include_ext_axes and ext_axes is None):
        ARM_STATE.enter_fault("post-calibration position read incomplete")
        _log_arm_init_event({"event": "verify_incomplete", "joints": joints, "ext_axes": ext_axes, "pose": pose})
        return _error("could not read a complete position after calibration - not marking READY")

    within_limits, limit_reason = _joints_within_limits(joints)
    if not within_limits:
        ARM_STATE.enter_fault(f"post-calibration joint reading out of range: {limit_reason}")
        _log_arm_init_event({"event": "verify_out_of_range", "joints": joints, "reason": limit_reason})
        return _error(f"post-calibration joint reading out of range, not marking READY: {limit_reason}")

    _log_arm_init_event({"event": "verify_ok", "joints": joints, "ext_axes": ext_axes, "pose": pose})
    ARM_STATE.advance("READY")
    _log_arm_init_event({"event": "ready", "duration_s": time.time() - calib_start})

    return _ok({
        "state": "READY",
        "movement_allowed": True,
        "encoder_loop_mode": encoder_loop_mode,
        "firmware": hello,
        "calibrated_axes": calibrated_axes,
        "joints": joints,
        "ext_axes": ext_axes,
        "pose": pose,
        "last_calibration": ARM_STATE.snapshot()["last_calibration"],
    })


@_control_action
@_arm_serial_transaction
def arm_home(args, **kw):
    if not _is_true(args.get("operator_confirmed", False)):
        return _error(
            "operator_confirmed must be true - homing drives joints to "
            "their physical limit switches; confirm the workspace is "
            "clear and an operator is authorizing this first"
        )
    try:
        _ensure_arm_connected()
        include_ext = bool(args.get("include_ext_axes", True))
        stages = _arm.home_robot(include_ext_axes=include_ext)
        ARM_STATE.observe_replies(stages)

        last = stages[-1] if stages else None
        if last is not None:
            reply = last["reply"]
            if reply is None:
                ARM_STATE.invalidate(f"arm_home timed out at stage '{last['stage']}'")
                return _error(f"homing timed out waiting for stage '{last['stage']}' - {len(stages)} stage(s) ran")
            if reply.get("msg") == "error":
                ARM_STATE.invalidate(f"arm_home failed at stage '{last['stage']}': {reply}")
                return _error(f"homing stopped at stage '{last['stage']}': {reply}")

        # Homing alone does not grant READY - that also requires params/
        # ext-axis config to have been (re)confirmed via arm_initialize.
        # This just records which axes are now known-homed.
        ARM_STATE.mark_calibrated(range(1, 10) if include_ext else range(1, 7))
        return _ok({"stages": stages})
    except Exception as e:
        ARM_STATE.invalidate(f"arm_home raised: {e}")
        return _error(str(e))


@_control_action
@_arm_serial_transaction
def arm_home_ordered(args, **kw):
    joints = args.get("joints")
    if not joints:
        return _error("joints is required (non-empty list of ints 1-9)")
    if not _is_true(args.get("operator_confirmed", False)):
        return _error(
            "operator_confirmed must be true - homing drives joints to "
            "their physical limit switches; confirm the workspace is "
            "clear and an operator is authorizing this first"
        )

    try:
        _ensure_arm_connected()
        stages = _arm.home_joints_ordered(joints)
        ARM_STATE.observe_replies(stages)

        last = stages[-1] if stages else None
        if last is not None:
            reply = last["reply"]
            if reply is None:
                ARM_STATE.invalidate(f"arm_home_ordered timed out at stage '{last['stage']}'")
                return _error(f"homing timed out waiting for stage '{last['stage']}' - {len(stages)} stage(s) ran")
            if reply.get("msg") == "error":
                ARM_STATE.invalidate(f"arm_home_ordered failed at stage '{last['stage']}': {reply}")
                return _error(f"homing stopped at stage '{last['stage']}': {reply}")

        ARM_STATE.mark_calibrated(joints)
        return _ok({"stages": stages})
    except Exception as e:
        ARM_STATE.invalidate(f"arm_home_ordered raised: {e}")
        return _error(str(e))


@_control_action
@_arm_serial_transaction
def arm_home_joints(args, **kw):
    joints = args.get("joints")
    if not joints:
        return _error("joints is required (non-empty list of ints 1-9)")
    if not _is_true(args.get("operator_confirmed", False)):
        return _error(
            "operator_confirmed must be true - homing drives joints to "
            "their physical limit switches; confirm the workspace is "
            "clear and an operator is authorizing this first"
        )

    try:
        _ensure_arm_connected()
        reply = _arm.home_joints(joints)
        ARM_STATE.observe_reply(reply)
        if reply is None:
            ARM_STATE.invalidate("arm_home_joints timed out")
            return _error("homing timed out waiting for a reply")
        if reply.get("msg") == "error":
            ARM_STATE.invalidate(f"arm_home_joints failed: {reply}")
            return _error(f"homing failed: {reply}")
        ARM_STATE.mark_calibrated(joints)
        return _ok({"reply": reply})
    except Exception as e:
        ARM_STATE.invalidate(f"arm_home_joints raised: {e}")
        return _error(str(e))


def arm_stop(args, **kw):
    try:
        _request_arm_stop()
        return _ok({"status": "stop sent"})
    except Exception as e:
        return _error(str(e))


def arm_enter_maintenance(args, **kw):
    # robot_firmware's handshake before flashing new Teensy firmware: stop
    # whatever's moving, disconnect _arm (actually closes the serial.Serial,
    # freeing TEENSY_PORT for arduino-cli/teensy_loader_cli), then set the
    # flag _ensure_arm_connected() checks - every arm_*/gripper tool that
    # goes through it starts failing immediately with a clear reason instead
    # of trying to reopen a port something else now owns.
    global _ARM_MAINTENANCE
    with _arm_connect_lock:
        try:
            if _ARM_MAINTENANCE:
                return _ok({"status": "already in maintenance mode", "port": TEENSY_PORT})
            try:
                if _arm.is_connected():
                    _arm.stop()
            except Exception:
                pass  # best-effort final stop, same stance as robot_stop
            _arm.disconnect()
            _ARM_MAINTENANCE = True
            ARM_STATE.note_disconnected("maintenance mode - firmware upload in progress")
            return _ok({"status": "released", "port": TEENSY_PORT})
        except Exception as e:
            return _error(str(e))


@_arm_serial_transaction
def arm_exit_maintenance(args, **kw):
    global _ARM_MAINTENANCE
    with _arm_connect_lock:
        _ARM_MAINTENANCE = False
        try:
            _ensure_arm_connected()
            return _ok({"status": "reconnected", "port": TEENSY_PORT})
        except Exception as e:
            _ARM_MAINTENANCE = True  # couldn't actually reconnect - stay blocked rather than claim success
            return _error(f"could not reconnect after maintenance: {e}")


@_control_action
def arm_gripper_open(args, **kw):
    try:
        _ensure_nano_connected()
        return _ok({"result": _nano.gripper_open()})
    except Exception as e:
        return _error(str(e))


@_control_action
def arm_gripper_close(args, **kw):
    try:
        _ensure_nano_connected()
        return _ok({"result": _nano.gripper_close()})
    except Exception as e:
        return _error(str(e))


# Spatial planning is deliberately read-only. No second camera/serial owner.
def _spatial_config():
    from arm_spatial_planning import vec
    from ar4_pose_math import load_handeye_calibration
    with open(os.path.join(_PROJECT_DIR, "arm_spatial_config.json")) as f:
        cfg = json.load(f)
    if cfg.get("tcp_verified") is not True:
        raise ValueError("TCP calibration must be verified by operator")
    path = cfg["handeye_result_path"]
    with open(path) as f:
        meta = json.load(f)
    cal = load_handeye_calibration(path)
    if cal is None or not meta.get("camera_serial"):
        raise ValueError("approved hand-eye calibration with serial required")
    return cfg, cal, meta["camera_serial"], vec(cfg["tcp_offset_flange_mm"], 3)


@_arm_serial_transaction
def arm_get_tcp_pose(args, **kw):
    try:
        from ar4_pose_math import rotation_from_pose
        from arm_spatial_planning import vec
        cfg, cal, serial, offset = _spatial_config()
        _ensure_arm_connected()
        pose = vec(_arm.get_pose(), 6)
        tcp = pose[:3] + rotation_from_pose(*pose[3:]) @ offset
        return _ok({"tcp_base_mm": tcp.tolist(), "flange_pose_mm_deg": pose.tolist(),
                    "frame": "ar4_base", "execution_allowed": False})
    except Exception as e:
        return _error(str(e))


@_arm_serial_transaction
def arm_get_object_relative_pose(args, **kw):
    try:
        from arm_spatial_planning import vec
        from arm_pick_place import geometry
        import numpy as np
        cfg, cal, serial, offset = _spatial_config()
        _ensure_arm_connected()
        if ARM_STATE.require_ready_for_axes(range(1, 10)) is not None:
            raise ValueError("all arm and carriage axes must be calibrated")
        _task_platform_stopped()
        # Operator must keep arm, platform and carriage stationary during capture.
        before = vec(_arm.get_pose(), 6)
        ext_before = vec(_arm.get_ext_axes(), 3)
        capture = _bridge_call_require_ack({"cmd": "capture_image"})
        after = vec(_arm.get_pose(), 6)
        ext_after = vec(_arm.get_ext_axes(), 3)
        if not np.allclose(before, after, atol=0.1, rtol=0) or not np.allclose(ext_before, ext_after, atol=0.1, rtol=0):
            raise ValueError("arm or carriage moved during capture")
        # Vision service uses a fresh image; native detection/segmentation adapter
        # is external and returns object-only pixel samples.
        image_path = _resolve_allowed_image_path(capture["color_image_path"])
        endpoint = os.environ.get("ROVER_OBJECT_PIXELS_URL")
        if not endpoint:
            raise ValueError("ROVER_OBJECT_PIXELS_URL is not configured")
        with open(image_path, "rb") as f:
            payload = json.dumps({"image_base64": base64.b64encode(f.read()).decode("ascii"),
                                  "object": args["object"]}).encode()
        req = urllib.request.Request(endpoint, data=payload, headers={"Content-Type": "application/json"})
        with urllib.request.urlopen(req, timeout=60) as response:
            detected = json.loads(response.read(1024 * 1024))
        pixels = detected["pixels"]
        if not isinstance(pixels, list) or not 24 <= len(pixels) <= 512:
            raise ValueError("invalid object pixel sample count")
        if len({tuple(p) for p in pixels}) != len(pixels):
            raise ValueError("duplicate object pixels")
        samples = _bridge_call_require_ack({"cmd": "get_camera_points",
                   "capture_id": capture["capture_id"], "pixels": pixels})
        _task_platform_stopped()
        if not np.allclose(before, vec(_arm.get_pose(),6), atol=0.1, rtol=0) or not np.allclose(ext_before, vec(_arm.get_ext_axes(),3), atol=0.1, rtol=0):
            raise ValueError("arm or carriage moved during detection")
        if samples["camera_serial"] != serial:
            raise ValueError("capture camera does not match hand-eye calibration")
        if len(samples["points_mm"]) < 10:
            raise ValueError("insufficient valid object depth samples")
        result = geometry(before, *cal, offset, samples["points_mm"], len(pixels))
        result.update({"capture_id": capture["capture_id"], "object": args["object"],
                       "flange_pose_at_capture": before.tolist(), "observed_at": time.time(),
                       "color_image_path": capture["color_image_path"], "bbox": detected.get("bbox"),
                       "frame": "ar4_base_at_capture", "ext_axes_at_capture": ext_before.tolist(),
                       "collision_checked": False, "execution_allowed": False})
        return _ok(result)
    except Exception as e:
        return _error(str(e))


def arm_generate_grasp_candidates(args, **kw):
    try:
        from arm_spatial_planning import grasp_candidates
        cfg, cal, serial, offset = _spatial_config()
        if cfg.get("flange_axes_verified") is not True:
            raise ValueError("flange +Z approach and +X closing axes must be verified")
        candidates = grasp_candidates(args["center_base_mm"], args["principal_axis_base"],
                                      offset, float(args.get("approach_mm", 80)), float(args["axis_ratio"]))
        return _ok({"candidates": candidates, "warning": "Geometry only: no IK, collision or execution approval"})
    except Exception as e:
        return _error(str(e))


# Higher-level tools: independent path approvals are never written by a
# Hermes tool; endpoint/limit checks alone are not trajectory validation.
def _read_config_digest():
    return hashlib.sha256(Path(_DEFAULTS_PATH).read_bytes()).hexdigest()


try:
    _LOADED_CONFIG_SHA = _read_config_digest()
except OSError:
    _LOADED_CONFIG_SHA = None


def _config_digest():
    current = _read_config_digest()
    if current != _LOADED_CONFIG_SHA:
        raise ValueError("arm config changed; restart controller and reinitialize before planning")
    return current


def _checked_snapshot():
    # The caller holds the serial transaction lock. Capture the stop
    # generation before reading the position, not after.
    with _arm_connect_lock:
        _ensure_arm_connected()
        rejection = ARM_STATE.require_ready_for_axes(range(1, 10))
        if rejection is not None:
            raise ValueError(rejection["error"])
        generation = _arm_stop_generation
        calibration = ARM_STATE.snapshot()["last_calibration"]
    if (_JOINT_LIMITS is None or _EXT_AXIS_LIMITS is None or
            len(_JOINT_LIMITS) != 6 or set(_EXT_AXIS_LIMITS) != {7, 8, 9} or
            any(not _finite_number(v) or v <= 0 for pair in _JOINT_LIMITS for v in pair) or
            any(not _finite_number(v) or v <= 0 for v in _EXT_AXIS_LIMITS.values())):
        raise ValueError("valid configured limits required for J1-J9")
    try:
        reply = _arm.get_position()
        joints, ext = _relative_position(reply)
        for ok, reason in (_joints_within_limits(joints), _ext_axes_within_limits(*ext)):
            if not ok:
                raise ValueError(reason)
        if not _arm.is_connected() or _arm_stop_generation != generation or ARM_STATE.get() != "READY":
            raise ValueError("controller changed during position snapshot")
        return {"joints": joints, "pose": list(reply["pose"][:6]), "ext_axes": ext,
                "calibration": calibration, "stop_generation": generation,
                "config_sha256": _config_digest()}
    except Exception as e:
        ARM_STATE.invalidate(f"position snapshot failed: {e}")
        raise


def _check_speed(args):
    speed = args.get("speed", 5)
    if not _finite_number(speed) or not 1 <= speed <= 100:
        raise ValueError("speed must be a finite percentage from 1 to 100")
    return speed


@_control_action
@_arm_serial_transaction
def arm_save_position(args, **kw):
    try:
        name = ops.name(args.get("name"))
        snap = _checked_snapshot()
        path = ops.saved_path(name)
        # _control_action covers concurrent writes to the same position file.
        if path.exists() and args.get("overwrite") is not True:
            return _error("position already exists; explicitly request overwrite")
        ops.write(path, {"name": name, "saved_at": time.time(), "snapshot": snap})
        return _ok({"success": True, "name": name, "joints": snap["joints"],
                    "ext_axes": snap["ext_axes"], "pose": snap["pose"],
                    "position_source": "firmware_reported", "path_validated": False})
    except Exception as e:
        return _error(str(e))


def _preview_movement(args, kind):
    speed = _check_speed(args)
    start = _checked_snapshot()
    control = ops.public_lease()
    record = {"kind": kind, "start": start, "speed": speed, "acc": 10, "dec": 10,
              "lease_owner": control["owner"], "lease_acquired_at": control["acquired_at"],
              "target_ext_axes": start["ext_axes"]}
    if kind == "relative_xyz":
        if args.get("frame", "base") != "base":
            raise ValueError("only base frame is supported; tool-frame transforms require separate verification")
        delta = [args.get(k, 0) for k in ("x", "y", "z")]
        if not all(map(_finite_number, delta)) or not any(delta):
            raise ValueError("x/y/z must be finite millimetres, with at least one nonzero offset")
        target = [a + b for a, b in zip(start["pose"][:3], delta)] + start["pose"][3:]
        if not all(map(_finite_number, target)) or math.hypot(*target[:3]) > 900:
            raise ValueError("Cartesian target outside loose 900 mm reach sanity bound")
        record.update({"delta_mm": delta, "frame": "base", "target_pose": target,
                       "trajectory": "firmware_move_j_joint_interpolated", "wrist": "A",
                       "kinematics_validated": False})
    elif kind == "saved_position":
        name = ops.name(args.get("name"))
        saved = ops.read(ops.saved_path(name))
        if not isinstance(saved, dict):
            raise ValueError("unknown saved position")
        old = saved["snapshot"]
        if old["config_sha256"] != start["config_sha256"]:
            raise ValueError("saved position belongs to a different arm configuration")
        if old["ext_axes"] != start["ext_axes"]:
            raise ValueError("carriage position differs from saved pose; reposition separately before recall")
        target = old["joints"]
        if not isinstance(target, list) or len(target) != 6 or not all(map(_finite_number, target)):
            raise ValueError("invalid saved joint positions")
        ok, reason = _joints_within_limits(target)
        if not ok:
            raise ValueError(reason)
        record.update({"name": name, "target_joints": target, "trajectory": "firmware_move_joints",
                       "kinematics_validated": False})
    elif kind == "joint_absolute":
        joint, degrees = args.get("joint"), args.get("degrees")
        if type(joint) is not int or not 1 <= joint <= 6 or not _finite_number(degrees):
            raise ValueError("joint must be 1-6 and degrees must be finite")
        target = list(start["joints"])
        target[joint - 1] = degrees
        ok, reason = _joints_within_limits(target)
        if not ok:
            raise ValueError(reason)
        # Read-only check; direct single-joint tool remains available.
        return {"success": True, "kind": kind, "start": start, "target_joints": target,
                "speed": speed, "limits_checked": True, "collision_checked": False,
                "execution_allowed": False}
    else:
        raise ValueError("kind must be relative_xyz, saved_position or joint_absolute")
    plan = ops.make_plan(record)
    return {"success": True, "plan": plan, "limits_checked": kind == "saved_position",
            "collision_checked": False, "execution_allowed": False,
            "approval_file": str(ops.plan_path(plan["plan_id"], "approvals")),
            "expires_in_s": ops.PLAN_TTL_S,
            "required_action": "independent path validation and explicit operator authorization; no motion sent"}


@_arm_serial_transaction
def arm_check_movement(args, **kw):
    try:
        return _ok(_preview_movement(args, args.get("kind")))
    except Exception as e:
        return _error(str(e))


def _execute_reviewed_plan(args, kind):
    if args.get("operator_confirmed") is not True:
        raise PermissionError("explicit human operator confirmation required")
    plan = ops.load_plan(args.get("plan_id"))
    if plan["kind"] != kind:
        raise ValueError("plan type does not match tool")
    control = ops.public_lease()
    if (plan["lease_owner"], plan["lease_acquired_at"]) != (control["owner"], control["acquired_at"]):
        raise PermissionError("control ownership changed since preview")
    # The approved plan, not new arguments, determines physical motion.
    if "speed" in args and args["speed"] != plan["speed"]:
        raise ValueError("requested speed differs from approved plan")
    if kind == "saved_position" and "name" in args and args["name"] != plan["name"]:
        raise ValueError("requested saved position differs from approved plan")
    if kind == "relative_xyz":
        for key, expected in zip(("x", "y", "z"), plan["delta_mm"]):
            if key in args and args[key] != expected:
                raise ValueError("requested offset differs from approved plan")
        if args.get("frame", "base") != "base":
            raise ValueError("requested frame differs from approved plan")
    # Exact match to prevent applying a reviewed path at a different pose,
    # after re-homing/reset/config changes or after a stop.
    start = _checked_snapshot()
    if start != plan["start"]:
        raise ValueError("starting position or controller state changed; make a new plan")
    # Do expensive geometry checks before acquiring the brief stop/dispatch
    # lock. A concurrent stop remains available during validation.
    approval = ops.read(ops.plan_path(plan["plan_id"], "approvals"))
    if isinstance(approval, dict) and approval.get("validator") == "local_conservative_joint_box_v1":
        from robot_trajectory import check_local
        checked = check_local(plan, Path(_PROJECT_DIR or "."), ops.ROOT)
        if (not checked.get("path_validated") or checked.get("scene_sha256") != approval.get("scene_sha256")
                or checked.get("geometry_sha256") != approval.get("geometry_sha256")):
            raise ValueError("local trajectory validation or scene changed")
    with _arm_connect_lock:
        if (_arm_stop_generation != start["stop_generation"] or _ARM_MAINTENANCE
                or not _arm.is_connected() or ARM_STATE.get() != "READY"):
            raise ValueError("controller state changed before dispatch")
        ops.consume_approved_plan(plan)
        try:
            if kind == "relative_xyz":
                _arm.send_cartesian_targets(plan["target_pose"], plan["target_ext_axes"], speed=plan["speed"])
            else:
                _arm.send_joint_targets(plan["target_joints"], plan["target_ext_axes"], speed=plan["speed"])
        except Exception as e:
            ARM_STATE.invalidate(f"approved path dispatch failed: {e}")
            raise
    try:
        reply = _arm.wait_joint_targets()
        joints, ext = _relative_position(reply)
        if (_arm_stop_generation != start["stop_generation"] or ARM_STATE.get() != "READY"
                or _ARM_MAINTENANCE or not _arm.is_connected()):
            raise ValueError("motion interrupted or controller state changed")
        if not _joints_within_limits(joints)[0] or not _ext_axes_within_limits(*ext)[0]:
            raise ValueError("reported position outside configured limits")
        if any(abs(a-b) > 0.02 for a,b in zip(ext, plan["target_ext_axes"])):
            raise ValueError("external-axis position mismatch")
        if kind == "saved_position":
            mismatch = any(abs(a-b) > 0.1 for a,b in zip(joints, plan["target_joints"]))
        else:
            actual, target = reply["pose"][:6], plan["target_pose"]
            mismatch = (any(abs(a-b) > 1 for a,b in zip(actual[:3], target[:3]))
                        or any(abs((a-b+180)%360-180) > 1 for a,b in zip(actual[3:], target[3:])))
        if mismatch:
            raise ValueError("firmware-reported endpoint differs from approved target")
        return {"success": True, "plan_id": plan["plan_id"], "reported_joints": joints,
                "reported_pose": reply["pose"][:6], "reported_ext_axes": ext,
                "position_source": "firmware_reported; open-loop is step counts"}
    except Exception as e:
        ARM_STATE.invalidate(f"reviewed path failed: {e}")
        raise ValueError(f"{e}; no automatic retry") from e


@_control_action
@_arm_serial_transaction
def arm_move_relative_xyz(args, **kw):
    try:
        if args.get("execute") is True:
            return _ok(_execute_reviewed_plan(args, "relative_xyz"))
        return _ok(_preview_movement(args, "relative_xyz"))
    except Exception as e:
        return _error(str(e))


@_control_action
@_arm_serial_transaction
def arm_move_to_saved_position(args, **kw):
    try:
        if args.get("execute") is True:
            return _ok(_execute_reviewed_plan(args, "saved_position"))
        return _ok(_preview_movement(args, "saved_position"))
    except Exception as e:
        return _error(str(e))


def platform_check_clearance(args, **kw):
    try:
        threshold = args.get("clearance_m", 0.6)
        if not _finite_number(threshold) or not 0.25 <= threshold <= 6:
            return _error("clearance_m must be between 0.25 and 6 metres")
        result = _bridge_call_require_ack({"cmd": "check_clearance", "clearance_m": threshold})
        if result.get("msg") != "clearance":
            raise ValueError("bridge does not support clearance; update and restart PL3.7.py")
        return _ok(result)
    except Exception as e:
        return _ok({"state": "unknown", "movement_authorized": False, "error": str(e)})


def robot_get_state(args, **kw):
    # Snapshot-only arm state avoids contending for USB while moving.
    state = {"arm": {**ARM_STATE.snapshot(), "connected": _arm.is_connected(),
                     "position_source": "controller state, not live position"},
             "platform": json.loads(platform_get_status({})),
             "clearance": json.loads(platform_check_clearance({})),
             "control": None, "saved_positions": [], "battery": {"stale": True}}
    try:
        state["control"] = ops.public_lease()
        state["saved_positions"] = ops.saved_names()
    except Exception as e:
        state["control"] = {"error": str(e)}
    try:
        battery = ops.read(Path(_PROJECT_DIR or ".") / "battery_state.json")
        if not isinstance(battery, dict) or not _finite_number(battery.get("last_reading_ts")):
            raise ValueError("battery telemetry missing")
        age = time.time() - battery["last_reading_ts"]
        stale = not 0 <= age <= 30
        state["battery"] = {"stale": stale, "reading_age_s": age,
                            **{k: battery.get(k) if not stale else None for k in
                               ("soc_percent", "voltage_v", "current_a", "power_w", "charge_state")}}
    except Exception as e:
        state["battery"] = {"stale": True, "error": str(e)}
    return _ok(state)


def robot_acquire_control(args, **kw):
    try:
        with ops.action_lock():
            return _ok(ops.acquire(args.get("owner")))
    except Exception as e:
        return _error(str(e))


def robot_release_control(args, **kw):
    try:
        with ops.action_lock():
            token = args.get("control_token")
            if ops.lease() is None:
                raise ValueError("NO_CONTROL_LEASE")
            ops.authorize(token)
            # A previously acknowledged drive can still be running after
            # the tool returns; stop it before relinquishing ownership.
            if _bridge_call_require_ack({"cmd": "stop_all"}).get("msg") != "ack":
                raise ValueError("platform stop not acknowledged; retaining lease")
            ops.release(token)
            return _ok({"success": True, "platform_stop_requested": True,
                        "note": "lease released; stop acknowledgement does not prove physical standstill"})
    except Exception as e:
        return _error(str(e))


def robot_get_safe_distance(args, **kw):
    try:
        return _ok(_bridge_call(dict(args, cmd="get_safe_distance")))
    except Exception as e:
        return _error(str(e))


def robot_calibrate_motion(args, **kw):
    try:
        return _ok(_bridge_call(dict(args, cmd="metric_calibrate")))
    except Exception as e:
        return _error(str(e))


def robot_move_distance(args, **kw):
    try:
        return _ok(_bridge_call(dict(args, cmd="metric_move")))
    except Exception as e:
        return _error(str(e))


def robot_rotate_angle(args, **kw):
    try:
        return _ok(_bridge_call(dict(args, cmd="metric_rotate")))
    except Exception as e:
        return _error(str(e))


def robot_get_position(args, **kw):
    try:
        return _ok(_bridge_call(dict(args, cmd="metric_position")))
    except Exception as e:
        return _error(str(e))


def robot_verify_movement(args, **kw):
    try:
        return _ok(_bridge_call(dict(args, cmd="metric_verify")))
    except Exception as e:
        return _error(str(e))


# Supervised manipulation pilot. Never execute generated poses automatically.
# The registration wrapper serializes ordinary tool calls within this process.
# Local physical isolation from other processes/manual controls is still required.
import functools
import uuid
from pathlib import Path

_TASK_LOCK = threading.RLock()
_TASK_CANCEL = threading.Event()
_TASK = None
_TASK_PATH = Path(_LOGS_DIR)/"arm_task.json"
_APPROVAL_PATH = Path(_LOGS_DIR)/"arm_task_approval.json"

def _task_platform_stopped():
    p = _bridge_call_require_ack({"cmd":"get_status"})
    if p.get("mode")!="MANUAL" or p.get("maintenance_mode") or p.get("last_cmd")!="S":
        raise ValueError("stop base and select MANUAL first; physically immobilize base/auger")
    if p.get("metric_active"):
        raise ValueError("metric movement active")

def _task_config():
    cfg, cal, serial, offset = _spatial_config()
    with open(os.path.join(_PROJECT_DIR,"arm_task_config.json")) as f:
        task_cfg=json.load(f)
    if cfg.get("flange_axes_verified") is not True:
        raise ValueError("verify flange axes first")
    return task_cfg, offset

def _task_save():
    from arm_pick_place import atomic_json
    atomic_json(_TASK_PATH,_TASK)

def _task_active():
    return _TASK is not None and _TASK["state"] in ("awaiting_approval","executing")

def _task_observe(object_name):
    reply=json.loads(arm_get_object_relative_pose({"object":object_name}))
    if "error" in reply: raise ValueError(reply["error"])
    return reply

def arm_detect_objects(args, **kw):
    # Single unique query; native detector rejects ambiguity, no guessed boxes.
    return arm_get_object_relative_pose(args,**kw)

def arm_locate_object(args, **kw):
    return arm_get_object_relative_pose(args,**kw)

def arm_plan_grasp(args, **kw):
    try:
        from arm_pick_place import plan_pick
        cfg, offset=_task_config()
        obs=_task_observe(args["object"])
        return _ok({"observation":obs,"candidates":plan_pick(obs,cfg,offset,args["object"]),
                    "collision_checked":False,"execution_allowed":False})
    except Exception as e: return _error(str(e))

def _task_begin(args,kind):
    global _TASK
    from arm_pick_place import plan_pick, make_steps
    from arm_spatial_planning import vec
    if _task_active(): raise ValueError("task already active")
    if os.environ.get("ROVER_SUPERVISED_ARM_TASKS")!="1":
        raise ValueError("supervised task pilot disabled locally")
    _task_platform_stopped()
    _ensure_arm_connected()
    if ARM_STATE.require_ready_for_axes(range(1,10)) is not None:
        raise ValueError("all axes must be calibrated")
    cfg,offset=_task_config()
    name=args["object"]
    if name not in cfg["objects"]: raise ValueError("object profile not locally taught")
    observation=None
    placement=None
    candidate=None
    if kind in ("pick_place","place"):
        placement=cfg["placements"][args["placement"]][name]
    if kind in ("pick","pick_place"):
        observation=_task_observe(name)
        if time.time()-observation["observed_at"]>30: raise ValueError("stale observation")
        options=plan_pick(observation,cfg,offset,name)
        idx=args.get("candidate_index",0)
        if type(idx) is not int or not 0<=idx<len(options): raise ValueError("bad candidate index")
        candidate=options[idx]
    steps=make_steps(candidate,placement,kind!="place")
    if kind=="place":
        steps.insert(0,{"action":"verify","label":"verify correct object held and taught placement compatible"})
    _TASK_CANCEL.clear()
    _APPROVAL_PATH.unlink(missing_ok=True)
    _TASK={"id":uuid.uuid4().hex,"kind":kind,"object":name,
           "state":"awaiting_approval","index":0,"steps":steps,
           "expected_pose":vec(_arm.get_pose(),6).tolist(),
           "ext_axes":vec(_arm.get_ext_axes(),3).tolist(),
           "observation":observation,"completed":[],"created_at":time.time(),
           "collision_checked":False,"supervised_only":True}
    _task_save()
    return _TASK

def arm_task_pick(args,**kw):
    try: return _ok(_task_begin(args,"pick"))
    except Exception as e: return _error(str(e))

def arm_task_place(args,**kw):
    try: return _ok(_task_begin(args,"place"))
    except Exception as e: return _error(str(e))

def arm_pick_and_place(args,**kw):
    try: return _ok(_task_begin(args,"pick_place"))
    except Exception as e: return _error(str(e))

def arm_get_task_status(args,**kw):
    if _TASK is not None: return _ok(_TASK)
    try:
        prev=json.loads(_TASK_PATH.read_text())
        if prev.get("state") in ("awaiting_approval","executing"):
            prev.update(state="interrupted",reason="Hermes restarted; do not resume automatically")
        return _ok(prev)
    except FileNotFoundError: return _ok({"state":"idle"})
    except Exception as e: return _error(str(e))

def _task_check():
    import numpy as np
    from arm_pick_place import pose_matches
    from arm_spatial_planning import vec
    if _TASK_CANCEL.is_set(): raise RuntimeError("canceled")
    _task_platform_stopped()
    _ensure_arm_connected()
    if ARM_STATE.require_ready_for_axes(range(1,10)) is not None: raise RuntimeError("arm readiness lost")
    if not pose_matches(_arm.get_pose(),_TASK["expected_pose"]):
        raise RuntimeError("arm pose changed; replan")
    if not np.allclose(vec(_arm.get_ext_axes(),3),_TASK["ext_axes"],atol=.1,rtol=0):
        raise RuntimeError("carriage changed; replan")

def arm_task_step(args,**kw):
    import numpy as np
    from arm_pick_place import check_approval, pose_matches
    from arm_spatial_planning import vec
    if not _task_active() or _TASK["state"]!="awaiting_approval": return _error("no pending stage")
    if args.get("task_id")!=_TASK["id"]: return _error("task ID mismatch")
    if os.environ.get("ROVER_SUPERVISED_ARM_TASKS")!="1": return _error("pilot disabled")
    try:
        ticket=json.loads(_APPROVAL_PATH.read_text())
        _APPROVAL_PATH.unlink()
        check_approval(ticket,_TASK)
    except Exception as e: return _error("local operator approval required: "+str(e))
    try:
        _task_check()
        step=_TASK["steps"][_TASK["index"]]
        _TASK["state"]="executing"
        _task_save()
        action=step["action"]
        if action=="move":
            pose=vec(step["pose"],6)
            if np.linalg.norm(pose[:3])>850: raise ValueError("outside rough reach bound")
            if _TASK_CANCEL.is_set(): raise RuntimeError("canceled")
            reply=_arm.move_cartesian(*pose.tolist(),speed=5)
            if not isinstance(reply,dict) or reply.get("msg")!="robot_pos" or ARM_STATE.observe_reply(reply):
                raise RuntimeError("move not confirmed")
            if reply.get("flag") not in (None,"","EC000000"):
                raise RuntimeError("unexpected motion flag")
            if not pose_matches(_arm.get_pose(),pose): raise RuntimeError("target pose not reached")
            _TASK["expected_pose"]=pose.tolist()
        elif action in ("open","close"):
            _ensure_nano_connected()
            if _TASK_CANCEL.is_set(): raise RuntimeError("canceled")
            result=_nano.gripper_open() if action=="open" else _nano.gripper_close()
            if result is False or isinstance(result,dict) and ("error" in result or result.get("msg")=="error"):
                raise RuntimeError("gripper command failed")
            # Existing Nano client may be fire-and-forget. Physical verify
            # stages remain mandatory; never infer held/released from this.
        elif action=="reobserve":
            obs=_task_observe(_TASK["object"])
            old=_TASK["observation"]
            if np.linalg.norm(vec(obs["center_base_mm"],3)-vec(old["center_base_mm"],3))>8:
                raise RuntimeError("object moved or localization changed; replan")
            if abs(np.dot(vec(obs["principal_axis_base"],3),vec(old["principal_axis_base"],3)))<.97:
                raise RuntimeError("object orientation changed; replan")
            _TASK["reobservation"]=obs
        elif action=="verify":
            # Local operator ticket is the evidence, not an AI-generated boolean.
            pass
        else: raise RuntimeError("unknown action")
        _task_check()
        _TASK["completed"].append({"index":_TASK["index"],"action":action,"time":time.time()})
        _TASK["index"]+=1
        _TASK["state"]="completed_supervised" if _TASK["index"]==len(_TASK["steps"]) else "awaiting_approval"
        _task_save()
        return _ok(_TASK)
    except Exception as e:
        _TASK_CANCEL.set()
        _TASK.update(state="failed",reason=str(e),gripper_state="unknown; inspect physically")
        try: _arm.stop()
        except Exception: pass
        try: _task_save()
        except Exception: pass
        return _error(str(e))

def arm_task_cancel(args,**kw):
    _TASK_CANCEL.set()
    result=robot_stop({},**kw)
    if _TASK is not None and _TASK["state"]=="awaiting_approval":
        _TASK.update(state="canceled",reason="operator stop",gripper_state="inspect physically")
        _task_save()
    return result

def guarded_handler(name,handler):
    # Emergency stop never waits behind a blocked serial move.
    @functools.wraps(handler)
    def wrapped(args,**kw):
        # Scoped RTK cancellation is administrative only. Never invoke an
        # arm/base stop implicitly from the Mission Analyst's tool call.
        if name=="mission_cancel":
            if not isinstance(args.get("mission_id"),str):
                return _error("exact mission_id required for administrative cancellation")
            if _task_active():
                return _error("supervised arm task active; Robot Operator must stop first")
            return handler(args,**kw)
        if name in ("arm_stop","robot_stop","platform_stop","mission_pause","mission_cancel","arm_task_cancel"):
            _TASK_CANCEL.set()
            if name in ("platform_stop","mission_pause","mission_cancel") and _task_active():
                try: _arm.stop()
                except Exception: pass
            return handler(args,**kw)
        if not _TASK_LOCK.acquire(blocking=False): return _error("another rover tool is running")
        try:
            if _task_active() and _TASK_CANCEL.is_set():
                _TASK.update(state="canceled",reason="stop requested")
                _task_save()
            if _task_active() and name not in ("arm_get_task_status","arm_task_step"):
                return _error("supervised arm task active; finish/cancel task first")
            return handler(args,**kw)
        finally: _TASK_LOCK.release()
    return wrapped

