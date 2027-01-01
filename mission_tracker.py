# mission_tracker.py
# Two levels of tracking, deliberately kept distinct:
#   - MISSION-level lifecycle: not_started -> running -> paused -> running
#     -> cancelled/completed (create/start/pause/resume/cancel below)
#   - TASK-level status per mission.json entry: pending -> in_progress ->
#     done/failed/skipped (start_current/complete_current)
#
# The legacy waypoint_index remains separate. An opt-in Python navigation
# supervisor can claim this tracker, bind the current goto task, and advance it
# only after the existing reviewed controllers report a successful arrival.
# Other task types remain agent-supervised.
#
# Persists to mission_state.json so progress survives a restart.

import json
import os
import time
import secrets
import tempfile

_DIR = os.path.dirname(os.path.abspath(__file__))
MISSION_FILE = os.path.join(_DIR, "mission.json")
STATE_FILE = os.path.join(_DIR, "mission_state.json")

VALID_OUTCOMES = ("done", "failed", "skipped")
MISSION_STATUSES = ("not_started", "running", "paused", "cancelled", "completed")


def _load_mission_tasks():
    with open(MISSION_FILE) as f:
        data = json.load(f)
    return data.get("mission", [])


def _default_state(tasks, source):
    return {
        "mission_status": "not_started",
        "mission_id": secrets.token_hex(16),
        "navigation_owner": None,
        "source": source,            # "mission.json" or "created"
        "loaded_at": time.time(),
        "current_index": 0 if tasks else None,
        "tasks_spec": tasks,
        "tasks": [
            {
                "id": t.get("id", f"task_{i}"),
                "type": t.get("type"),
                "status": "pending",
                "started_at": None,
                "completed_at": None,
                "notes": None,
            }
            for i, t in enumerate(tasks)
        ],
    }


class MissionTracker:

    def __init__(self):
        self.state = self._load_or_init_state()

    def _load_or_init_state(self):
        if os.path.exists(STATE_FILE):
            try:
                with open(STATE_FILE) as f:
                    state = json.load(f)
                if len(state.get("tasks", [])) == len(state.get("tasks_spec", [])):
                    return state
            except (json.JSONDecodeError, OSError):
                pass
        # No usable saved state - fall back to whatever's in mission.json,
        # as a not-yet-started mission (does NOT auto-start it).
        return _default_state(_load_mission_tasks(), source="mission.json")

    def _save_state(self):
        # Atomic replacement prevents a restarted executor reading a partial state.
        fd, path = tempfile.mkstemp(dir=os.path.dirname(STATE_FILE) or ".")
        try:
            with os.fdopen(fd, "w") as f:
                json.dump(self.state, f, indent=2)
                f.flush()
                os.fsync(f.fileno())
            os.replace(path, STATE_FILE)
        finally:
            if os.path.exists(path):
                os.unlink(path)

    # ------------------------------------------------------------------
    # Mission-level lifecycle
    # ------------------------------------------------------------------

    def create(self, tasks):
        """Define a brand-new mission from an explicit task list (same
        shape as mission.json's "mission" array) instead of the static
        file - e.g. one the agent assembled itself. Does NOT touch
        mission.json on disk; the created mission lives only in
        mission_state.json until overwritten by another create()/reset()."""
        if self.state.get("navigation_owner"):
            return {"error": "pause or cancel the supervised mission first"}
        if not isinstance(tasks, list) or not tasks:
            return {"error": "tasks must be a non-empty list"}
        self.state = _default_state(tasks, source="created")
        self._save_state()
        return self.progress()

    def reset(self):
        """Reload mission.json fresh and reset every task back to pending -
        for starting the FILE-based mission over, not resuming one, and
        not for restoring a create()'d mission (there's nothing to go back
        to - create a new one instead)."""
        if self.state.get("navigation_owner"):
            return {"error": "pause or cancel the supervised mission first"}
        self.state = _default_state(_load_mission_tasks(), source="mission.json")
        self._save_state()
        return self.progress()

    def start(self):
        if self.state.get("navigation_owner"):
            return {"error": "mission navigation already active"}
        if self.state["mission_status"] == "cancelled":
            return {"error": "mission was cancelled - mission_create or mission_reset a new one first"}
        if self.state["mission_status"] == "completed":
            return {"error": "mission already completed - mission_create or mission_reset a new one first"}
        self.state["mission_status"] = "running"
        self._save_state()
        return self.progress()

    def pause(self):
        if self.state["mission_status"] != "running":
            return {"error": f"mission is {self.state['mission_status']}, not running - nothing to pause"}
        self.state["navigation_owner"] = None
        self.state["mission_status"] = "paused"
        self._save_state()
        return self.progress()

    def resume(self):
        if self.state["mission_status"] != "paused":
            return {"error": f"mission is {self.state['mission_status']}, not paused - nothing to resume"}
        # Deliberately just flips the status back to running - does NOT
        # restart any motion itself. Whatever comes next (a drive/arm
        # call, or mission_start_current_task) is a separate, explicit step.
        self.state["mission_status"] = "running"
        self._save_state()
        return self.progress()

    def cancel(self):
        self.state["navigation_owner"] = None
        self.state["mission_status"] = "cancelled"
        self._save_state()
        return self.progress()

    # ------------------------------------------------------------------
    # Task-level status
    # ------------------------------------------------------------------

    def progress(self):
        tasks = self.state["tasks"]
        tasks_spec = self.state["tasks_spec"]
        current_index = self.state["current_index"]
        current_task = None
        if current_index is not None and 0 <= current_index < len(tasks):
            # Merge tracked status fields with the task's own definition
            # (lat/lon/steps/etc.) so the caller gets "what is this task" +
            # "how is it going" in one.
            current_task = {**tasks_spec[current_index], **tasks[current_index]}
        return {
            "mission_status": self.state["mission_status"],
            "mission_id": self.state["mission_id"],
            "navigation_owner": self.state.get("navigation_owner"),
            "source": self.state["source"],
            "current_index": current_index,
            "current_task": current_task,
            "total_tasks": len(tasks),
            "done_count": sum(1 for t in tasks if t["status"] == "done"),
            "failed_count": sum(1 for t in tasks if t["status"] == "failed"),
            "tasks": tasks,
        }

    def _require_running(self):
        status = self.state["mission_status"]
        if status != "running":
            return f"mission is {status}, not running - call mission_start or mission_resume first"
        return None

    def claim_navigation(self, owner):
        if self._require_running():
            return {"error": self._require_running()}
        if (not isinstance(owner, str) or len(owner) != 32
                or any(c not in "0123456789abcdef" for c in owner)):
            return {"error": "invalid navigation owner"}
        if self.state.get("navigation_owner"):
            return {"error": "navigation already owned; pause/cancel before restarting"}
        self.state["navigation_owner"] = owner
        self._save_state()
        return self.progress()

    def release_navigation(self, owner):
        if owner and self.state.get("navigation_owner") == owner:
            self.state["navigation_owner"] = None
            self._save_state()
        return self.progress()

    def navigation_step(self, owner, mission_id, index, task_id, operation):
        p = self.progress()
        task = p.get("current_task") or {}
        if (not owner or p["navigation_owner"] != owner or p["mission_id"] != mission_id
                or p["mission_status"] != "running" or p["current_index"] != index
                or task.get("id") != task_id or task.get("type") != "goto"):
            return {"error": "mission navigation binding changed"}
        if operation == "start":
            return self.start_current(owner)
        if operation == "arrived" and task.get("status") == "in_progress":
            return self.complete_current("done", "verified navigation executor arrival", owner)
        return {"error": "invalid supervised navigation operation"}

    def start_current(self, owner=None):
        """Mark the current task in_progress (idempotent - calling this
        again on an already in_progress task is a no-op, not an error)."""
        if self.state.get("navigation_owner") and self.state["navigation_owner"] != owner:
            return {"error": "current task owned by supervised navigation"}
        blocked = self._require_running()
        if blocked:
            return {"error": blocked}

        idx = self.state["current_index"]
        if idx is None:
            return {"error": "no current task - mission complete or empty"}
        task = self.state["tasks"][idx]
        if task["status"] == "pending":
            task["status"] = "in_progress"
            task["started_at"] = time.time()
            self._save_state()
        return self.progress()

    def complete_current(self, outcome, notes=None, owner=None):
        """Mark the current task done/failed/skipped and advance to the
        next one. Does NOT retry or re-attempt a failed task automatically -
        that decision belongs to whoever is driving the mission (the
        agent), not this tracker. If this was the last task, the mission
        itself is marked completed."""
        if self.state.get("navigation_owner") and self.state["navigation_owner"] != owner:
            return {"error": "current task owned by supervised navigation"}
        blocked = self._require_running()
        if blocked:
            return {"error": blocked}
        if outcome not in VALID_OUTCOMES:
            return {"error": f"outcome must be one of {VALID_OUTCOMES}"}

        idx = self.state["current_index"]
        if idx is None:
            return {"error": "no current task to complete - mission already finished"}

        task = self.state["tasks"][idx]
        task["status"] = outcome
        task["completed_at"] = time.time()
        task["notes"] = notes

        next_index = idx + 1
        if next_index < len(self.state["tasks"]):
            self.state["current_index"] = next_index
        else:
            self.state["current_index"] = None
            self.state["mission_status"] = "completed"

        self._save_state()
        return {"completed_task": task, **self.progress()}
