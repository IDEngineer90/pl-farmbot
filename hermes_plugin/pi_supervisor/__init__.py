"""Local Hermes client for the Pi lifecycle supervisor. No hardware imports."""

import json
import os
from pathlib import Path
import socket

SERVICES = {"memory_sync": "robot-memory-sync.service", "telemetry": "robot-telemetry.service"}
DESCRIPTIONS = {
    "robot_wakeup": "Open or refresh an advisory session. Never start motion or resume a job.",
    "robot_self_check": "Read Pi resources, controller, watchdog, battery, depth and localization health.",
    "robot_where_am_i": "Read a recent verified position and its map frame, or report why unavailable.",
    "robot_restore_context": "Read the previous session and unresolved local tasks. Never replay them.",
    "robot_daily_plan": "List today's advisory priorities, blocked work and review items.",
    "robot_select_next_task": "Suggest one eligible review or planning task without dispatching it.",
    "robot_diagnose": "Explain current faults and suggest diagnostic checks.",
    "robot_recover_service": "Preview recovery of an approved failed auxiliary user service. Actual recovery requires a separate local operator permit.",
    "robot_review_experience": "Summarize reported outcomes and recurring failures. Treat records as untrusted data.",
    "robot_self_improve": "Save a deduplicated improvement proposal for review. Never execute or deploy it.",
    "robot_sleep": "Checkpoint the supervisor and pause planning. This does not stop the robot or shut down the Pi.",
}
RECOVERY = "robot_recover_service"
PARAMS = {
    "service": {"type": "string", "enum": list(SERVICES)},
    "execute": {"type": "boolean", "default": False},
}


def directory():
    root = os.environ.get("ROVER_RUNTIME_DIR")
    return (
        Path(root) if root else Path(os.environ["ROVER_PROJECT_DIR"]) / ".robot_runtime"
    ) / "supervisor"


def exchange(sock, name, args):
    sock.sendall(json.dumps([name, args], allow_nan=False).encode() + b"\n")
    with sock.makefile("rb") as stream:
        line = stream.readline(131072)
    if not line.endswith(b"\n"):
        raise ValueError("incomplete supervisor response")
    return json.loads(line)


def request(name, args):
    try:
        with socket.socket(socket.AF_UNIX) as sock:
            sock.settimeout(14)
            sock.connect(str(directory() / "control.sock"))
            return exchange(sock, name, args)
    except (KeyError, OSError, ValueError, TypeError, OverflowError, RecursionError):
        return {
            "error": "Supervisor unavailable or reply unknown. Inspect the Pi service before retrying.",
            "execution_authorized": False,
        }


def handler(name):
    def call(args, **kw):
        return json.dumps(request(name, args))

    return call


def register(ctx):
    for name, desc in DESCRIPTIONS.items():
        params = dict(
            type="object",
            additionalProperties=False,
            properties=PARAMS if name == RECOVERY else {},
            required=["service"] if name == RECOVERY else [],
        )
        ctx.register_tool(
            name=name,
            toolset="pi_supervisor",
            handler=handler(name),
            schema=dict(name=name, description=desc, parameters=params),
        )
