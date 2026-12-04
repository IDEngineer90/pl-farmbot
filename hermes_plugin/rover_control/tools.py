# Hermes handlers are HTTP clients. Only PL3.7.py owns robot connections.
# Arm operations return tracked action IDs; poll arm_get_action for results.
# No tool in this module opens a Teensy/Nano serial connection.

import base64
import http.client
import json
import os
import urllib.error
import urllib.request
import uuid

_PROJECT_DIR = os.environ.get("ROVER_PROJECT_DIR")


BRIDGE_HOST = "127.0.0.1"
BRIDGE_PORT = 8765
BRIDGE_TIMEOUT_S = 5.0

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


def platform_get_gps(args, **kw):
    # STUBBED - the real RTK unit is damaged/disconnected (PL3.7.py's
    # gnss_rtk import is replaced by _GNSSDisabled, see that file). This
    # intentionally does NOT call the bridge - there is no real data
    # behind it yet to call out for.
    #
    # TO SWITCH TO LIVE DATA once the unit is repaired:
    #   1. Restore the real `import gnss_rtk` in PL3.7.py and remove the
    #      _GNSSDisabled stub.
    #   2. Add a "get_gps" case to PL3.7.py's _handle_control_command()
    #      that returns real gnss_rtk.lat/lon/fix_quality/sats and
    #      gnss_rtk.get_heading(lat, lon).
    #   3. Replace this function's body with:
    #        return _ok(_bridge_call({"cmd": "get_gps"}))
    #      (same pattern as every other platform_* tool here) and delete
    #      this whole comment block.
    return _ok({
        "mock": True,
        "note": "Hardcoded placeholder - real GPS/RTK unit is currently disconnected.",
        "lat": 0.0,
        "lon": 0.0,
        "fix_quality": 0,
        "satellites": 0,
        "heading_deg": None,
    })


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


def platform_stop(args, **kw):
    try:
        return _ok(_bridge_call({"cmd": "stop"}))
    except Exception as e:
        return _error(str(e))


def platform_set_precision(args, **kw):
    try:
        return _ok(_bridge_call({"cmd": "set_precision", "on": bool(args["on"])}))
    except Exception as e:
        return _error(str(e))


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


def mission_create(args, **kw):
    try:
        return _ok(_bridge_call({"cmd": "mission_create", "tasks": args["tasks"]}))
    except Exception as e:
        return _error(str(e))


def mission_start(args, **kw):
    try:
        return _ok(_bridge_call({"cmd": "mission_start"}))
    except Exception as e:
        return _error(str(e))


def mission_pause(args, **kw):
    try:
        return _ok(_bridge_call({"cmd": "mission_pause"}))
    except Exception as e:
        return _error(str(e))


def mission_resume(args, **kw):
    try:
        return _ok(_bridge_call({"cmd": "mission_resume"}))
    except Exception as e:
        return _error(str(e))


def mission_cancel(args, **kw):
    try:
        return _ok(_bridge_call({"cmd": "mission_cancel"}))
    except Exception as e:
        return _error(str(e))


def mission_get_progress(args, **kw):
    try:
        return _ok(_bridge_call({"cmd": "mission_get_progress"}))
    except Exception as e:
        return _error(str(e))


def mission_start_current_task(args, **kw):
    try:
        return _ok(_bridge_call({"cmd": "mission_start_current_task"}))
    except Exception as e:
        return _error(str(e))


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
    try:
        return _ok(_bridge_call({"cmd": "robot_stop"}))
    except Exception as exc:
        return _error(f"stop delivery failed; physical state unknown: {exc}")


def _arm_request(command, args, *, tracked=True):
    payload = {}
    try:
        payload = dict(args)
        payload["cmd"] = command
        if tracked:
            # Reuse a supplied request_id for a deliberate retry. Never retry
            # automatically after an ambiguous transport failure.
            payload.setdefault("request_id", uuid.uuid4().hex)
        return _ok(_bridge_call(payload))
    except Exception as exc:
        result = {"error": str(exc), "physical_completion_verified": False}
        if tracked:
            result.update(request_id=payload.get("request_id"), outcome="unknown",
                guidance="Do not blindly repeat motion. Retry identical arguments with this request_id on the same controller instance, or inspect arm status.")
        return _ok(result)


def arm_get_status(args, **kw):
    return _arm_request("arm_get_status", args, tracked=False)


def arm_get_action(args, **kw):
    return _arm_request("arm_get_action", args, tracked=False)


def arm_stop(args, **kw):
    return _arm_request("arm_stop", args, tracked=False)


def arm_get_pose(args, **kw):
    return _arm_request("arm_get_pose", args)


def arm_get_joints(args, **kw):
    return _arm_request("arm_get_joints", args)


def arm_get_ext_axes(args, **kw):
    return _arm_request("arm_get_ext_axes", args)


def arm_move_joints(args, **kw):
    return _arm_request("arm_move_joints", args)


def arm_move_cartesian(args, **kw):
    return _arm_request("arm_move_cartesian", args)


def arm_move_ext_axes(args, **kw):
    return _arm_request("arm_move_ext_axes", args)


def arm_home(args, **kw):
    return _arm_request("arm_home", args)


def arm_home_ordered(args, **kw):
    return _arm_request("arm_home_ordered", args)


def arm_home_joints(args, **kw):
    return _arm_request("arm_home_joints", args)


def arm_gripper_open(args, **kw):
    return _arm_request("arm_gripper_open", args)


def arm_gripper_close(args, **kw):
    return _arm_request("arm_gripper_close", args)
