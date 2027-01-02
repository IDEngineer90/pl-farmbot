"""One authoritative persistent mission state, shared by PL and navigation.

Only the local GPS navigator can mark a goto task done with arrival evidence.
Other action tasks retain the existing mission tool lifecycle.
"""
import copy
import functools
import json
import math
import os
import tempfile
import threading
import time
import uuid

_DIR = os.path.dirname(os.path.abspath(__file__))
MISSION_FILE = os.path.join(_DIR, "mission.json")
STATE_FILE = os.path.join(_DIR, "mission_state.json")
VALID_OUTCOMES = ("done", "failed", "skipped")
MISSION_STATUSES = ("not_started", "running", "paused", "cancelled", "completed")


def number(x, lo, hi):
    return type(x) in (int, float) and lo <= x <= hi and math.isfinite(x)


def validate_tasks(tasks, allow_empty=False):
    if not isinstance(tasks, list) or not (0 if allow_empty else 1) <= len(tasks) <= 200:
        raise ValueError("invalid mission task list")
    ids = set()
    for i, task in enumerate(tasks):
        if not isinstance(task, dict):
            raise ValueError("invalid task")
        ident = task.get("id", f"task_{i}")
        if not isinstance(ident, str) or not 1 <= len(ident) <= 128 or ident in ids:
            raise ValueError("task IDs must be unique nonempty strings")
        ids.add(ident)
        if task.get("type") == "goto":
            if not (number(task.get("lat"), -90, 90) and number(task.get("lon"), -180, 180)
                    and number(task.get("radius_m"), .20, 10)):
                raise ValueError("goto requires valid lat/lon and radius_m 0.20..10")
        elif task.get("type") == "action":
            if not isinstance(task.get("steps"), list):
                raise ValueError("action requires a steps list")
        else:
            raise ValueError("unsupported task type")
    json.dumps(tasks, allow_nan=False)
    return copy.deepcopy(tasks)


def _load_mission_tasks(path):
    with open(path) as f:
        data = json.load(f)
    return validate_tasks(data.get("mission", []), allow_empty=True)


def _default_state(tasks, source):
    return {
        "mission_id": uuid.uuid4().hex,
        "mission_status": "not_started",
        "source": source,
        "loaded_at": time.time(),
        "current_index": 0 if tasks else None,
        "pause_reason": None,
        "tasks_spec": copy.deepcopy(tasks),
        "tasks": [
            {"id": t.get("id", f"task_{i}"), "type": t.get("type"), "status": "pending",
             "started_at": None, "completed_at": None, "notes": None}
            for i, t in enumerate(tasks)
        ],
    }


def synchronized(fn):
    @functools.wraps(fn)
    def wrapped(self, *args, **kw):
        with self.lock:
            return fn(self, *args, **kw)
    return wrapped


class MissionTracker:
    def __init__(self, mission_file=None, state_file=None):
        self.lock = threading.RLock()
        self.mission_file = mission_file or MISSION_FILE
        self.state_file = state_file or STATE_FILE
        self.state = self._load_or_init_state()
        # Never replay a movement merely because the previous process died.
        if self.state["mission_status"] == "running":
            self.state.update(mission_status="paused", pause_reason="controller_restart")
        self._save_state()

    def _load_or_init_state(self):
        if not os.path.exists(self.state_file):
            return _default_state(_load_mission_tasks(self.mission_file), "mission.json")
        # A corrupt checkpoint is an explicit startup failure, not a silently
        # reset mission that might send the robot back to already-visited tasks.
        with open(self.state_file) as f:
            state = json.load(f)
        spec = validate_tasks(state["tasks_spec"], allow_empty=True)
        tasks = state["tasks"]
        if not isinstance(tasks, list) or len(tasks) != len(spec):
            raise ValueError("mission checkpoint shape mismatch")
        status, idx = state.get("mission_status"), state.get("current_index")
        if status not in MISSION_STATUSES or (idx is not None and (type(idx) is not int or not 0 <= idx < len(tasks))):
            raise ValueError("invalid mission checkpoint status/index")
        if (status == "completed" and idx is not None) or (idx is None and tasks and status not in ("completed", "cancelled")):
            raise ValueError("inconsistent mission checkpoint index")
        for i, (t, s) in enumerate(zip(tasks, spec)):
            if (t.get("id") != s.get("id", f"task_{i}") or t.get("type") != s["type"]
                    or t.get("status") not in ("pending", "in_progress", *VALID_OUTCOMES)):
                raise ValueError("inconsistent mission task checkpoint")
            if idx is not None and ((i < idx and t["status"] not in VALID_OUTCOMES)
                    or (i == idx and t["status"] not in ("pending", "in_progress"))
                    or (i > idx and t["status"] != "pending")):
                raise ValueError("inconsistent waypoint progress")
        state.setdefault("mission_id", uuid.uuid4().hex)
        state.setdefault("pause_reason", None)
        return state

    def _save_state(self):
        directory = os.path.dirname(os.path.abspath(self.state_file))
        fd, tmp = tempfile.mkstemp(dir=directory, prefix=".mission-")
        try:
            with os.fdopen(fd, "w") as f:
                json.dump(self.state, f, indent=2, allow_nan=False)
                f.flush()
                os.fsync(f.fileno())
            os.replace(tmp, self.state_file)
            dfd = os.open(directory, os.O_RDONLY)
            try:
                os.fsync(dfd)
            finally:
                os.close(dfd)
        finally:
            if os.path.exists(tmp):
                os.unlink(tmp)

    @synchronized
    def create(self, tasks):
        if self.state["mission_status"] in ("running", "paused"):
            return {"error": "cancel or finish the current mission before replacing it"}
        try:
            tasks = validate_tasks(tasks)
        except (ValueError, TypeError) as e:
            return {"error": str(e)}
        self.state = _default_state(tasks, "created")
        self._save_state()
        return self.progress()

    @synchronized
    def delete(self, mission_id):
        """Remove the active saved plan/progress, not the audit log/template.

        Persist an explicit empty checkpoint so restart cannot resurrect
        the deleted route from mission.json.
        """
        if not isinstance(mission_id,str) or mission_id!=self.state.get("mission_id") or not self.state["tasks_spec"]:
            return {"error":"mission ID mismatch or no saved mission"}
        if self.state["mission_status"]=="running":
            return {"error":"pause or cancel the mission before deleting"}
        self.state=_default_state([], "deleted")
        self.state["mission_id"]=None
        self._save_state()
        return self.progress()

    @synchronized
    def reset(self):
        if self.state["mission_status"] in ("running", "paused"):
            return {"error": "cancel or finish the current mission before resetting"}
        self.state = _default_state(_load_mission_tasks(self.mission_file), "mission.json")
        self._save_state()
        return self.progress()

    @synchronized
    def start(self):
        if self.state["mission_status"] != "not_started" or self.state["current_index"] is None:
            return {"error": "only a nonempty not_started mission may start; use resume for a paused mission"}
        self.state.update(mission_status="running", pause_reason=None)
        self._save_state()
        return self.progress()

    @synchronized
    def pause(self, reason="operator_pause"):
        if self.state["mission_status"] != "running":
            return {"error": f"mission is {self.state['mission_status']}, not running"}
        self.state.update(mission_status="paused", pause_reason=str(reason)[:200])
        self._save_state()
        return self.progress()

    @synchronized
    def resume(self):
        if self.state["mission_status"] != "paused":
            return {"error": "only a paused mission may resume"}
        self.state.update(mission_status="running", pause_reason=None)
        self._save_state()
        return self.progress()

    @synchronized
    def cancel(self):
        if self.state["mission_status"] == "completed":
            return {"error": "completed mission cannot be cancelled"}
        self.state.update(mission_status="cancelled", pause_reason=None)
        self._save_state()
        return self.progress()

    @synchronized
    def progress(self):
        tasks, spec, idx = self.state["tasks"], self.state["tasks_spec"], self.state["current_index"]
        current = {**spec[idx], **tasks[idx]} if idx is not None else None
        return copy.deepcopy({
            "mission_id": self.state["mission_id"],
            "mission_status": self.state["mission_status"],
            "pause_reason": self.state["pause_reason"],
            "source": self.state["source"], "current_index": idx, "current_task": current,
            "total_tasks": len(tasks), "done_count": sum(t["status"] == "done" for t in tasks),
            "failed_count": sum(t["status"] == "failed" for t in tasks),
            "tasks": tasks, "tasks_spec": spec,
        })

    @synchronized
    def start_current(self):
        p = self.progress()
        if p["mission_status"] != "running" or p["current_index"] is None:
            return {"error": "no running mission task"}
        task = self.state["tasks"][p["current_index"]]
        if task["status"] == "pending":
            task.update(status="in_progress", started_at=time.time())
            self._save_state()
        return self.progress()

    @synchronized
    def complete_current(self, outcome, notes=None):
        p = self.progress()
        if p["mission_status"] != "running" or p["current_task"] is None:
            return {"error": "no running mission task"}
        if outcome not in VALID_OUTCOMES:
            return {"error": "invalid outcome"}
        if outcome == "done" and p["current_task"]["type"] == "goto":
            return {"error": "GPS arrival must be verified by the local RTK controller"}
        return self._complete(outcome, notes)

    @synchronized
    def complete_gps(self, mission_id, task_id, arrival):
        """Local-only completion; not exposed as a generic Hermes tool."""
        p = self.progress()
        t = p["current_task"]
        if (p["mission_status"] != "running" or not t or t["type"] != "goto"
                or t["status"] != "in_progress" or p["mission_id"] != mission_id or t["id"] != task_id):
            return {"error": "arrival no longer matches the active task"}
        if (not isinstance(arrival, dict) or arrival.get("fix_quality") != 4
                or arrival.get("stationary_command") is not True
                or type(arrival.get("fix_count")) is not int or arrival["fix_count"] < 3
                or not number(arrival.get("distance_m"), 0, t["radius_m"])
                or not number(arrival.get("lat"), -90, 90) or not number(arrival.get("lon"), -180, 180)
                or not isinstance(arrival.get("fix_epochs"),list)
                or not all(isinstance(e,str) and e for e in arrival["fix_epochs"])
                or len(set(arrival["fix_epochs"])) < 3
                or not number(arrival.get("observed_at"), 0, time.time() + .1)
                or time.time() - arrival["observed_at"] > 2):
            return {"error": "invalid RTK arrival evidence"}
        from rtk_mission import distance
        if distance((arrival["lat"],arrival["lon"]),(t["lat"],t["lon"])) > t["radius_m"]:
            return {"error":"arrival coordinates outside requested radius"}
        return self._complete("done", "verified RTK waypoint arrival", arrival)

    def _complete(self, outcome, notes, arrival=None):
        idx = self.state["current_index"]
        task = self.state["tasks"][idx]
        task.update(status=outcome, completed_at=time.time(), notes=notes)
        if arrival is not None:
            task["arrival"] = copy.deepcopy(arrival)
        if idx + 1 < len(self.state["tasks"]):
            self.state["current_index"] = idx + 1
        else:
            self.state.update(current_index=None, mission_status="completed")
        self._save_state()
        return {"completed_task": copy.deepcopy(task), **self.progress()}
