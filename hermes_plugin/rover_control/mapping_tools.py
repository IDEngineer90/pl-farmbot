"""Mapping lifecycle tools: start/stop/save the standalone depth-only
RTAB-Map worker (mapping/worker.cpp, built separately - see mapping/README.md)
and report its live status.

The worker is a separate, read-only subprocess - its own header comment
says "Never opens a camera or issues motion." These tools only manage
that subprocess and the capture.enabled marker file it watches; they
never drive anything themselves.

robot_mapping_load and robot_relocalize are honest stubs, not fake
implementations: mapping/worker.cpp has no load-existing-database or
localization mode yet (it only ever builds a brand-new map and refuses
to start if the given db_path already exists), so there is nothing
real for these to do until that firmware-equivalent C++ work lands.
They report supported:false with a reason instead of pretending.
"""
import json
import os
import subprocess
import threading
import time
import uuid
from pathlib import Path

from . import tools as core
from . import advanced_tools as adv
from . import operator_store as ops
from .advanced_tools import handler, unpack
from autonomy_envelope import arm_parked

MAPPING_RUNTIME = Path(
    os.environ.get("ROVER_MAPPING_RUNTIME") or (ops.ROOT / "mapping_runtime")
)
WORKER_BINARY = os.environ.get(
    "ROVER_MAPPING_WORKER_BIN", "build/mapping/pl_rtabmap_worker"
)
# Generous vs the worker's ~33ms frame interval and its own 1s map-update
# pacing (Rtabmap/DetectionRate=0, gated by the 1.0s check in worker.cpp's
# loop) - a status this old means the worker is stuck or dead, not just
# between updates.
STATUS_STALE_S = 2.0
WORKER_EXIT_TIMEOUT_S = 10.0

_lock = threading.Lock()
_proc = None  # subprocess.Popen, set only inside robot_mapping_start
_proc_db_path = None


def _status_path():
    return MAPPING_RUNTIME / "status.json"


def _read_status():
    return ops.read(_status_path())


def _alive():
    return _proc is not None and _proc.poll() is None


def _require_parked():
    env = ops.read(adv.PROJECT / "autonomy_envelope.json", {})
    if not isinstance(env.get("park_joints"), list) or not isinstance(
        env.get("park_ext_axes"), list
    ):
        raise ValueError(
            "autonomy_envelope.json not commissioned - park_joints/"
            "park_ext_axes required before mapping (the camera's map "
            "reference is only valid with the arm/carriage parked)"
        )
    snapshot = core._checked_snapshot()
    if not arm_parked(snapshot, env):
        raise ValueError(
            "arm/carriage outside commissioned park - the mapping "
            "camera's reference transform would be invalid"
        )


@handler
def robot_mapping_status(args):
    status = _read_status()
    result = {"worker_running": _alive(), "runtime_dir": str(MAPPING_RUNTIME)}
    if status is None:
        result.update(
            tracking=False,
            reason="no status.json yet - worker not started, or hasn't published one",
        )
        return result
    age = time.time() - status.get("updated_ts", 0)
    result.update(status)
    result["status_age_s"] = round(age, 3)
    result["stale"] = not (0 <= age <= STATUS_STALE_S)
    result["tracking"] = status.get("status") == "tracking" and not result["stale"]
    return result


@handler
def robot_mapping_start(args):
    db_path = args.get("db_path")
    if not isinstance(db_path, str) or not db_path.strip():
        raise ValueError("db_path (path to a NEW database file) required")
    db_path = str(Path(db_path))
    if args.get("operator_confirmed") is not True:
        raise ValueError(
            "operator_confirmed required - this launches a real subprocess "
            "and reconfigures the shared camera's IR/depth streams"
        )
    with ops.action_lock():
        if (ops.ROOT / "arm_scan_hold.json").exists():
            raise ValueError("release the arm scan hold before mapping")
        with _lock:
            if _alive():
                raise ValueError("mapping worker already running; stop it first")
            if Path(db_path).exists():
                raise ValueError(f"refusing to overwrite existing database: {db_path}")
            _require_parked()
            MAPPING_RUNTIME.mkdir(parents=True, exist_ok=True)
            # Clear a previous session's status so robot_mapping_status
            # can't report a stale prior run as if it were this one.
            stale = _status_path()
            if stale.exists():
                stale.unlink()
            global _proc, _proc_db_path
            _proc = subprocess.Popen([WORKER_BINARY, str(MAPPING_RUNTIME), db_path])
            _proc_db_path = db_path
            session = uuid.uuid4().hex
            (MAPPING_RUNTIME / "capture.enabled").write_text(session)
    return {"started": True, "db_path": db_path, "pid": _proc.pid, "session": session}


@handler
def robot_mapping_stop(args):
    with ops.action_lock():
        with _lock:
            marker = MAPPING_RUNTIME / "capture.enabled"
            if marker.exists():
                marker.unlink()
            if not _alive():
                return {
                    "stopped": True,
                    "already_stopped": True,
                    "status": _read_status(),
                    "db_path": _proc_db_path,
                }
            deadline = time.monotonic() + WORKER_EXIT_TIMEOUT_S
            while _proc.poll() is None and time.monotonic() < deadline:
                time.sleep(0.1)
            forced = False
            if _proc.poll() is None:
                forced = True
                _proc.terminate()
                try:
                    _proc.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    _proc.kill()
                    _proc.wait(timeout=5)
            db_path = _proc_db_path
    return {"stopped": True, "forced": forced, "status": _read_status(), "db_path": db_path}


@handler
def robot_mapping_save(args):
    data = unpack(robot_mapping_stop(args))
    status = data.get("status") or {}
    if not status.get("database_saved"):
        raise ValueError(
            "worker exited without confirming database_saved - check "
            "build/mapping/worker.lock, disk space, or the db path"
        )
    return {"saved": True, "db_path": data.get("db_path"), "status": status}


@handler
def robot_mapping_load(args):
    return {
        "supported": False,
        "reason": (
            "mapping/worker.cpp has no load-existing-database or "
            "localization mode yet - it only ever builds a brand-new map "
            "and refuses to start if the given db_path already exists. "
            "Needs that worker extended first (tracked separately)."
        ),
    }


@handler
def robot_relocalize(args):
    return {
        "supported": False,
        "reason": (
            "depends on robot_mapping_load's missing localization mode "
            "in mapping/worker.cpp - not implemented yet."
        ),
    }
