#!/usr/bin/env python3
"""Persistent goal coordinator for PL. No motor, arm or serial authority.

Observe and coordinate the existing executors; simulations are isolated from
live evidence. A reviewed physical run is dispatched by the existing executor,
not this process. Python 3.11+, standard library only (plus project task_tree).
"""
import argparse
import contextlib
import fcntl
import http.client
import json
import math
import os
from pathlib import Path
import re
import sqlite3
import sys
import time
import uuid

KINDS = ("inspect", "gps_check", "waypoints", "goto_pose", "find", "pick", "plant")
RUN_ID = re.compile(r"[0-9a-f]{32}")
MAX_RECORD = 1024 * 1024
TERMINAL = {"observed", "simulated", "completed", "blocked", "interrupted", "cancelled"}


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def number(x, lo, hi):
    return type(x) in (int, float) and lo <= x <= hi and math.isfinite(x)


def encode(value):
    return json.dumps(value, allow_nan=False, sort_keys=True, separators=(",", ":"))


def obj(value):
    require(isinstance(value, dict), "expected JSON object")
    return value


def exact(value, required, optional=()):
    obj(value)
    require(set(required) <= set(value) <= set(required) | set(optional), "unexpected or missing fields")


def label(x):
    require(isinstance(x, str) and 1 <= len(x.strip()) <= 120, "invalid name")
    return x.strip()


def leaf(skill, **parameters):
    return {"node": "skill", "skill": skill, "parameters": parameters}


def plan(kind, params, goal_id):
    """Deterministic, validated intent -> existing executor format."""
    require(kind in KINDS, "unknown objective")
    title = "goal:" + goal_id + ":" + kind
    if kind in ("inspect", "gps_check"):
        exact(params, ())
        return {"title": title, "steps": [{"kind": kind}]}
    if kind == "waypoints":
        exact(params, ("waypoints",))
        wps = params["waypoints"]
        require(isinstance(wps, list) and 1 <= len(wps) <= 20, "1..20 GPS waypoints required")
        tasks = []
        for i, w in enumerate(wps):
            exact(w, ("lat", "lon", "radius_m"))
            require(number(w["lat"], -90, 90) and number(w["lon"], -180, 180)
                    and number(w["radius_m"], .20, 10), "invalid waypoint or radius")
            tasks.append({"id": f"{goal_id}-{i+1}", "type": "goto", **w})
        return {"title": title, "legacy_mission": {"mission": tasks},
                "steps": [{"kind": "gps_check"}] +
                         [{"kind": "gps_waypoint", "target": w} for w in tasks]}
    if kind == "goto_pose":
        exact(params, ("x_m", "y_m", "yaw_deg", "map_id", "max_speed_mps", "tolerance_m"))
        require(number(params["x_m"], -10000, 10000) and number(params["y_m"], -10000, 10000)
                and number(params["yaw_deg"], -180, 180)
                and number(params["max_speed_mps"], .01, 1)
                and number(params["tolerance_m"], .02, 1), "invalid local target")
        map_id = label(params["map_id"])
        tree = leaf("goto_pose", goal={k: params[k] for k in ("x_m", "y_m", "yaw_deg")},
                    max_speed_mps=params["max_speed_mps"], tolerance_m=params["tolerance_m"])
    else:
        exact(params, ("object",))
        target = label(params["object"])
        skill = {"find": "locate_object", "pick": "pick_object", "plant": "plant_seedling"}[kind]
        tree = leaf(skill, object=target)
        map_id = None
    return {"title": title, "tree": tree, "map_id": map_id,
            "steps": [{"kind": "inspect"}, {"kind": "task_tree"}]}


def read_json(path):
    with path.open("rb") as f:
        raw = f.read(MAX_RECORD + 1)
    require(len(raw) <= MAX_RECORD, "oversize record")
    return obj(json.loads(raw))


class Bridge:
    """Existing PL loopback interface, strictly restricted to observations."""
    COMMANDS = {"get_status", "get_gps", "check_clearance", "mission_get_progress"}

    def get(self, cmd):
        require(cmd in self.COMMANDS, "not an observation")
        return self._request({"cmd": cmd})

    def prepare_mission(self, tasks, runtime):
        """Explicit local staging only. Existing cooperative lock and lease apply."""
        require(runtime is not None, "runtime directory required")
        runtime.mkdir(parents=True, exist_ok=True)
        from mission_tracker import validate_tasks
        validate_tasks(tasks)
        with (runtime / "action.lock").open("a") as lock:
            fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
            require(not (runtime/"control.json").exists(), "release existing control lease first")
            current = self.get("mission_get_progress")
            require(current.get("mission_status") in ("not_started","cancelled","completed"),
                    "finish or cancel prior mission before staging")
            return self._request({"cmd":"mission_create","tasks":tasks,"expected_mission_id":current.get("mission_id")})

    def _request(self, doc):
        conn = http.client.HTTPConnection("127.0.0.1", 8765, timeout=3)
        try:
            conn.request("POST", "/command", encode(doc), {"Content-Type": "application/json"})
            response = conn.getresponse()
            raw = response.read(MAX_RECORD + 1)
            require(response.status == 200 and len(raw) <= MAX_RECORD, "bridge response invalid")
            result = obj(json.loads(raw))
            require(result.get("msg") != "error", str(result.get("data", "bridge error"))[:300])
            encode(result)  # reject NaN
            return result
        finally:
            conn.close()


def check_gps(gps):
    require(gps.get("msg") == "gps" and gps.get("mock") is False, "no live GNSS observation")
    require(number(gps.get("lat"), -90, 90) and number(gps.get("lon"), -180, 180),
            "position unavailable")
    require(number(gps.get("heading_deg"), 0, 360), "heading unavailable")
    require(type(gps.get("fix_quality")) is int and gps["fix_quality"] == 4, "RTK FIXED required")
    require(number(gps.get("fix_age_s"), 0, 2) and number(gps.get("heading_age_s"), 0, 2),
            "GNSS position or heading stale")
    # PL deliberately labels raw GNSS observations verified=False. Never
    # convert successful reception into a commissioned navigation pose.
    return {"raw_gps": gps, "navigation_authorized": False,
            "note": "Fresh RTK FIXED and heading received; heading quality and commissioning not certified."}


class Observer:
    name = "observe"

    def __init__(self, bridge=None, health=None):
        self.bridge = bridge or Bridge()
        self.health = health or self.supervisor_health

    @staticmethod
    def supervisor_health():
        from hermes_plugin.pi_supervisor import request
        reply = obj(request("robot_self_check", {}))
        require("error" not in reply, reply.get("error", "supervisor error"))
        report = obj(reply.get("result"))
        require(isinstance(report.get("faults"), list), "supervisor report incomplete")
        return report

    def perform(self, step, goal, p):
        k = step["kind"]
        if k == "gps_check":
            return check_gps(self.bridge.get("get_gps"))
        if k == "inspect":
            # The existing supervisor aggregates battery, depth, watchdog,
            # host and localization. No duplicate hardware owners.
            health = self.health()
            return {"health": health, "ready_for_motion": False}
        if k == "gps_waypoint":
            return {"handoff": {"tool":"mission_create","arguments":{"tasks":p["legacy_mission"]["mission"]},
                                "local_stage_command":"stage-rtk","local_start":"PL AUTO button"},
                    "execution_authorized":False,
                    "note":"Stage the exact mission, attach the tracker mission ID, then review and start locally."}
        if k == "task_tree":
            if goal["kind"] in ("pick", "plant"):
                raise Blocked("SKILL_UNCOMMISSIONED", "Existing pick/plant task-tree leaves are preview only.")
            return {"handoff": {"tool": "robot_plan_task",
                                "arguments": {"goal": p["title"], "tree": p["tree"]},
                                "expected_map_id": p["map_id"]},
                    "execution_authorized": False}
        raise ValueError("unknown step")


class Blocked(Exception):
    def __init__(self, code, detail):
        super().__init__(detail)
        self.code = code


class Sim:
    name = "sim"

    def __init__(self, fail=""):
        require(fail in ("", "gps_check", "inspect", "gps_waypoint", "task_tree"), "invalid fault injection")
        self.fail = fail

    def perform(self, step, goal, p):
        k = step["kind"]
        if self.fail == k:
            raise Blocked("SIMULATED_" + k.upper(), "Injected failure: " + k)
        if k == "inspect":
            return {"simulated": True, "checks": ["platform", "battery", "camera", "localization"]}
        if k == "gps_check":
            return {"simulated": True, "fix_quality": 4, "heading_available": True}
        if k == "gps_waypoint":
            # Contract-level simulation only; not dynamics or accuracy.
            return {"simulated": True, "waypoint_id": step["target"]["id"], "arrival_fixture": True}
        if k == "task_tree":
            import task_tree as bt

            class Fixture:
                def skill_status(self, skill):
                    return {"registered": True, "physical": skill != "locate_object", "commissioned": False}

                def execute_skill(self, skill, params, dry_run):
                    require(dry_run is True, "fixture only")
                    return bt.SUCCESS

                def eval_condition(self, name):
                    return True

                def interrupt_leaf(self):
                    pass
            run = bt.TaskTreeExecutor(Fixture(), p["tree"], dry_run=True)
            run.start()
            for _ in range(100):
                if run.state != bt.RUNNING:
                    break
                run.tick()
            require(run.state == bt.DONE, "task-tree simulation did not complete")
            return {"simulated": True, "task_tree": run.status()}
        raise ValueError("unknown step")


class Coordinator:
    def __init__(self, db, backend, runtime=None, clock=time.time):
        self.path = Path(db).resolve()
        self.path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
        self.backend, self.runtime, self.clock = backend, Path(runtime) if runtime is not None else None, clock
        self.db = sqlite3.connect(self.path, timeout=5)
        self.db.row_factory = sqlite3.Row
        self.db.executescript("""
        PRAGMA journal_mode=WAL;
        PRAGMA synchronous=FULL;
        CREATE TABLE IF NOT EXISTS goals (
          id TEXT PRIMARY KEY, kind TEXT NOT NULL, mode TEXT NOT NULL,
          priority INTEGER NOT NULL, created REAL NOT NULL, state TEXT NOT NULL,
          plan TEXT NOT NULL, step INTEGER NOT NULL DEFAULT 0,
          attempts INTEGER NOT NULL DEFAULT 0, detail TEXT NOT NULL DEFAULT '{}',
          run_id TEXT UNIQUE);
        CREATE TABLE IF NOT EXISTS events (
          seq INTEGER PRIMARY KEY, goal_id TEXT NOT NULL, at REAL NOT NULL,
          event TEXT NOT NULL, body TEXT NOT NULL);
        CREATE TABLE IF NOT EXISTS improvements (
          code TEXT PRIMARY KEY, occurrences INTEGER NOT NULL, evidence_goal TEXT,
          report TEXT NOT NULL);
        CREATE TABLE IF NOT EXISTS periodic (
          mode TEXT PRIMARY KEY, last_at REAL NOT NULL);
        """)

    @contextlib.contextmanager
    def exclusive(self):
        # A separate lock covers observation + persistent checkpoint.
        # It prevents overlapping CLI ticks and daemon ticks.
        p = self.path.with_suffix(self.path.suffix + ".lock")
        with p.open("a") as stream:
            fcntl.flock(stream, fcntl.LOCK_EX)
            try:
                yield
            finally:
                fcntl.flock(stream, fcntl.LOCK_UN)

    def close(self):
        self.db.close()

    def event(self, gid, event, body):
        self.db.execute("INSERT INTO events(goal_id,at,event,body) VALUES(?,?,?,?)",
                        (gid, self.clock(), event, encode(body)))

    def submit(self, kind, params, priority=5):
        require(type(priority) is int and 1 <= priority <= 9, "priority 1..9")
        gid = uuid.uuid4().hex
        p = plan(kind, params, gid)
        with self.exclusive(), self.db:
            self._insert(gid, kind, priority, p)
        return gid

    def _insert(self, gid, kind, priority, p):
        self.db.execute("INSERT INTO goals(id,kind,mode,priority,created,state,plan) VALUES(?,?,?,?,?,'queued',?)",
                        (gid, kind, self.backend.name, priority, self.clock(), encode(p)))
        self.event(gid, "planned", p)

    def periodic(self, interval):
        """Only schedule read-only checks, never discover/execute physical work."""
        require(number(interval, 30, 86400), "monitor interval 30..86400 seconds")
        with self.exclusive(), self.db:
            row = self.db.execute("SELECT last_at FROM periodic WHERE mode=?", (self.backend.name,)).fetchone()
            if row and self.clock() - row[0] < interval:
                return []
            outstanding = self.db.execute(
                "SELECT 1 FROM goals WHERE mode=? AND kind IN ('inspect','gps_check') "
                "AND state IN ('queued','running','inflight') LIMIT 1", (self.backend.name,)).fetchone()
            if outstanding:
                return []
            ids = []
            for kind in ("inspect", "gps_check"):
                gid = uuid.uuid4().hex
                self._insert(gid, kind, 9, plan(kind, {}, gid))
                ids.append(gid)
            self.db.execute("INSERT INTO periodic VALUES(?,?) ON CONFLICT(mode) DO UPDATE SET last_at=excluded.last_at",
                            (self.backend.name, self.clock()))
            return ids

    def get(self, gid):
        row = self.db.execute("SELECT * FROM goals WHERE id=?", (gid,)).fetchone()
        require(row is not None, "unknown goal")
        out = dict(row)
        for k in ("plan", "detail"):
            out[k] = json.loads(out[k])
        return out

    def status(self, gid=None):
        if gid is not None:
            out = self.get(gid)
            out["events"] = [dict(at=r["at"], event=r["event"], body=json.loads(r["body"]))
                             for r in self.db.execute("SELECT * FROM events WHERE goal_id=? ORDER BY seq DESC LIMIT 100",
                                                      (gid,))]
            return out
        rows = [self.get(r[0]) for r in self.db.execute("SELECT id FROM goals ORDER BY created DESC LIMIT 50")]
        return {"goals": rows, "improvements": [dict(r) | {"report": json.loads(r["report"])}
                                                for r in self.db.execute("SELECT * FROM improvements ORDER BY occurrences DESC")]}

    def update(self, gid, state, detail, step=None, attempts=None, run_id=None):
        current = self.get(gid)
        self.db.execute("UPDATE goals SET state=?,detail=?,step=?,attempts=?,run_id=? WHERE id=?",
                        (state, encode(detail), current["step"] if step is None else step,
                         current["attempts"] if attempts is None else attempts,
                         current["run_id"] if run_id is None else run_id, gid))

    def failure(self, gid, code, detail):
        evidence = {"code": code, "detail": str(detail)[:500], "mode": self.backend.name}
        self.update(gid, "blocked", evidence)
        self.event(gid, "failure", evidence)
        self.improvement(gid, code, evidence)

    def improvement(self, gid, code, evidence):
        report = {"status": "needs_review", "evidence": evidence,
                  "test": "Reproduce with recorded inputs, fix the underlying component, rerun regression and verify.",
                  "deployed": False}
        key = self.backend.name + ":" + code
        self.db.execute("""INSERT INTO improvements VALUES(?,1,?,?)
                         ON CONFLICT(code) DO UPDATE SET occurrences=occurrences+1,
                         evidence_goal=excluded.evidence_goal,report=excluded.report""",
                        (key, gid, encode(report)))

    def tick(self):
        with self.exclusive():
            # Inflight means the prior process died after checkpointing.
            # Never assume success or automatically replay an unknown action.
            with self.db:
                for row in self.db.execute("SELECT id FROM goals WHERE mode=? AND state='inflight'",
                                           (self.backend.name,)).fetchall():
                    self.update(row[0], "interrupted", {"reason": "prior step outcome unknown"})
                    self.event(row[0], "interrupted", {"automatic_replay": False})
                row = self.db.execute(
                    "SELECT id FROM goals WHERE mode=? AND state IN ('queued','running') "
                    "ORDER BY priority,created,id LIMIT 1", (self.backend.name,)).fetchone()
                if not row:
                    return None
                gid = row[0]
                g = self.get(gid)
                step = g["plan"]["steps"][g["step"]]
                self.update(gid, "inflight", {"step": step}, attempts=g["attempts"] + 1)
                self.event(gid, "step_started", step)
            try:
                result = obj(self.backend.perform(step, g, g["plan"]))
                encode(result)
            except Blocked as e:
                with self.db:
                    self.failure(gid, e.code, str(e))
                return self.get(gid)
            except Exception as e:
                # Retry only pure observations, at most twice over separate
                # ticks. No physical or unknown-outcome retry.
                with self.db:
                    if step["kind"] in ("inspect", "gps_check") and g["attempts"] == 0:
                        self.update(gid, "running", {"retry": True, "error": str(e)[:300]})
                        self.event(gid, "retry_scheduled", {"error": str(e)[:300]})
                    else:
                        self.failure(gid, "OBSERVATION_FAILED", str(e))
                return self.get(gid)
            with self.db:
                self.event(gid, "step_result", result)
                if self.backend.name == "sim":
                    require(result.get("simulated") is True, "fixture must mark simulation")
                if "handoff" in result:
                    self.update(gid, "awaiting_rtk" if g["kind"]=="waypoints" else "awaiting_executor", result)
                else:
                    next_step = g["step"] + 1
                    done = next_step == len(g["plan"]["steps"])
                    state = ("simulated" if self.backend.name == "sim" else "observed") if done else "running"
                    self.update(gid, state, result, step=next_step, attempts=0)
                    if done:
                        self.event(gid, state, {"physical_mission_completed": False})
                    elif self.backend.name == "observe" and step["kind"] == "inspect":
                        faults = result.get("health", {}).get("faults")
                        if faults:
                            self.failure(gid, "SUPERVISOR_HOLD", ", ".join(map(str, faults)))
                # Keep diagnostic outcomes honest: an observed report with
                # faults is still useful, and is recorded as a finding.
                if result.get("health", {}).get("faults"):
                    faults = result["health"]["faults"]
                    self.event(gid, "diagnostic_findings", {"faults": faults})
                    for finding in sorted(set(map(str, faults)))[:32]:
                        self.improvement(gid, "HEALTH_" + finding[:80],
                                         {"finding": finding[:200], "mode": self.backend.name})
            return self.get(gid)

    def attach(self, gid, run_id):
        """Track an independently dispatched, existing executor run.

        The plan history binds the run to the exact goal title and tree.
        This does not start motion or take over cancellation authority.
        """
        require(self.backend.name == "observe" and self.runtime, "observe mode and runtime required")
        require(isinstance(run_id, str) and RUN_ID.fullmatch(run_id), "invalid run ID")
        with self.exclusive(), self.db:
            g = self.get(gid)
            require(g["mode"] == "observe" and g["state"] == "awaiting_executor", "goal not awaiting run")
            p = g["plan"]
            history = read_json(self.runtime / "task_history" / (run_id + ".json"))
            run = read_json(self.runtime / "task_runs" / (run_id + ".json"))
            require(history.get("kind") == "phase4_task" and history.get("goal") == p["title"]
                    and history.get("tree") == p["tree"], "run is not this exact goal")
            if p["map_id"] is not None:
                require(history.get("preview_maps") == [p["map_id"]], "map mismatch")
            require(run.get("run_id") == run_id and run.get("task_plan_id") == history.get("plan_id")
                    and run.get("dry_run") is False, "not a live matching executor run")
            self.update(gid, "tracking_executor", {"external_run": run_id}, run_id=run_id)
            self.event(gid, "external_run_attached", {"run_id": run_id})
        return self.poll(gid)

    def poll(self, gid):
        with self.exclusive(), self.db:
            g = self.get(gid)
            require(g["mode"] == self.backend.name == "observe" and g["run_id"],
                    "goal has no matching external run")
            if g["state"] in TERMINAL:
                return g
            require(g["state"] == "tracking_executor", "goal not tracking an external run")
            rid = g["run_id"]
            try:
                r = read_json(self.runtime / "task_runs" / (rid + ".json"))
                h = read_json(self.runtime / "task_history" / (rid + ".json"))
                require(r.get("run_id") == rid and r.get("dry_run") is False
                        and r.get("task_plan_id") == h.get("plan_id") and h.get("goal") == g["plan"]["title"]
                        and h.get("tree") == g["plan"]["tree"], "external run identity changed")
                require(g["plan"]["map_id"] is None or h.get("preview_maps") == [g["plan"]["map_id"]],
                        "external map mismatch")
            except Exception as e:
                self.update(gid, "tracking_executor", {"error": str(e)[:300], "outcome_unknown": True})
                return self.get(gid)
            state = r.get("state")
            if state == "done" and g["kind"] == "goto_pose":
                self.update(gid, "completed", {"executor_evidence": r}, step=len(g["plan"]["steps"]))
                self.event(gid, "executor_completed", r)
            elif state == "done" and g["kind"] == "find":
                self.update(gid, "observed", {"executor_evidence": r}, step=len(g["plan"]["steps"]))
                self.event(gid, "executor_observed", r)
            elif state in ("needs_help", "cancelled", "stopped", "refused"):
                self.failure(gid, "EXECUTOR_" + state.upper(), str(r.get("reason")))
                self.event(gid, "executor_terminal", r)
            else:
                age = self.clock() - r["updated_at"] if number(r.get("updated_at"), 0, 1e12) else None
                fresh = age is not None and 0 <= age <= 5
                self.update(gid, "tracking_executor", {"executor_evidence": r,
                            "outcome_unknown": state != "running" or not fresh})
            return self.get(gid)

    def _rtk_match(self, g, p):
        require(p.get("msg")=="mission_progress"
                and p.get("tasks_spec")==g["plan"]["legacy_mission"]["mission"],
                "tracker mission differs from exact coordinator plan")
        mid=p.get("mission_id")
        require(isinstance(mid,str) and RUN_ID.fullmatch(mid), "invalid tracker mission ID")
        if g["run_id"]:
            require(mid==g["run_id"],"tracker mission ID changed")
        return mid

    def stage_rtk(self, gid):
        """Called only by the local CLI after explicit operator confirmation."""
        require(self.backend.name=="observe","observe mode required")
        with self.exclusive(), self.db:
            g=self.get(gid)
            require(g["mode"]=="observe" and g["state"]=="awaiting_rtk" and g["kind"]=="waypoints",
                    "goal not awaiting RTK staging")
            p=self.backend.bridge.prepare_mission(g["plan"]["legacy_mission"]["mission"],self.runtime)
            mid=self._rtk_match(g,p)
            require(p.get("mission_status")=="not_started","staged mission must not start motion")
            self.update(gid,"tracking_rtk",{"tracker_mission":p,"motion_authorized":False},run_id=mid)
            self.event(gid,"rtk_staged",{"mission_id":mid})
        return self.get(gid)

    def attach_rtk(self,gid):
        require(self.backend.name=="observe","observe mode required")
        with self.exclusive(),self.db:
            g=self.get(gid)
            require(g["mode"]=="observe" and g["state"]=="awaiting_rtk" and g["kind"]=="waypoints",
                    "goal not awaiting RTK mission")
            p=self.backend.bridge.get("mission_get_progress")
            mid=self._rtk_match(g,p)
            self.update(gid,"tracking_rtk",{"tracker_mission":p},run_id=mid)
            self.event(gid,"rtk_attached",{"mission_id":mid})
        return self.poll_rtk(gid)

    def poll_rtk(self,gid):
        with self.exclusive(),self.db:
            g=self.get(gid)
            require(g["mode"]==self.backend.name=="observe" and g["run_id"],"not an RTK tracker goal")
            if g["state"] in TERMINAL:
                return g
            require(g["state"]=="tracking_rtk","not tracking an RTK mission")
            try:
                p=self.backend.bridge.get("mission_get_progress")
                if p.get("source")=="deleted" and p.get("mission_id") is None and p.get("total_tasks")==0:
                    self.update(gid,"cancelled",{"reason":"active tracker mission deleted; do not restage automatically"})
                    self.event(gid,"rtk_mission_deleted",{"mission_id":g["run_id"]})
                    return self.get(gid)
                self._rtk_match(g,p)
            except Exception as exc:
                self.update(gid,"tracking_rtk",{"outcome_unknown":True,"error":str(exc)[:300]})
                return self.get(gid)
            state=p.get("mission_status")
            if state=="completed":
                tasks=p.get("tasks",[])
                from rtk_mission import distance
                wanted=g["plan"]["legacy_mission"]["mission"]
                valid=isinstance(tasks,list) and len(tasks)==len(wanted)
                if valid:
                    for t,w in zip(tasks,wanted):
                        a=t.get("arrival",{}) if isinstance(t,dict) else {}
                        if not (isinstance(t,dict) and isinstance(a,dict) and t.get("id")==w["id"] and t.get("status")=="done"
                              and a.get("fix_quality")==4 and a.get("stationary_command") is True
                              and type(a.get("fix_count")) is int and a["fix_count"]>=3
                              and isinstance(a.get("fix_epochs"),list)
                              and all(isinstance(e,str) and e for e in a["fix_epochs"])
                              and len(set(a["fix_epochs"]))>=3
                              and number(a.get("lat"),-90,90) and number(a.get("lon"),-180,180)
                              and number(a.get("distance_m"),0,w["radius_m"])
                              and distance((a["lat"],a["lon"]),(w["lat"],w["lon"]))<=w["radius_m"]):
                            valid=False
                            break
                if valid:
                    self.update(gid,"completed",{"tracker_mission":p},step=len(g["plan"]["steps"]))
                    self.event(gid,"rtk_completed",p)
                else:
                    self.failure(gid,"RTK_ARRIVAL_EVIDENCE_MISSING","not every waypoint has verified arrival")
            elif state=="cancelled":
                self.failure(gid,"RTK_CANCELLED","original tracker cancelled mission")
            else:
                self.update(gid,"tracking_rtk",{"tracker_mission":p,"paused":state=="paused",
                                                "outcome_unknown":state not in ("not_started","running","paused")})
            return self.get(gid)

    def poll_all(self):
        ids = [r[0] for r in self.db.execute("SELECT id FROM goals WHERE mode=? AND state='tracking_executor'",
                                             (self.backend.name,))]
        rtk_ids = [r[0] for r in self.db.execute("SELECT id FROM goals WHERE mode=? AND state='tracking_rtk'",
                                                 (self.backend.name,))]
        return [self.poll(gid) for gid in ids]+[self.poll_rtk(gid) for gid in rtk_ids]

    def cancel(self, gid):
        with self.exclusive(), self.db:
            g = self.get(gid)
            require(g["mode"] == self.backend.name and g["state"] in ("queued", "running", "awaiting_executor", "awaiting_rtk"),
                    "cannot cancel here; external runs must be stopped by the original executor")
            self.update(gid, "cancelled", {"reason": "operator cancelled coordinator goal"})
            self.event(gid, "cancelled", {})

    def retry(self, gid):
        with self.exclusive(), self.db:
            g = self.get(gid)
            require(g["mode"] == self.backend.name and g["state"] in ("blocked", "interrupted")
                    and not g["run_id"], "external or active run cannot be retried here")
            require(g["mode"] == "sim" or g["kind"] in ("inspect", "gps_check"),
                    "physical intent requires a fresh reviewed goal")
            self.update(gid, "queued", {"reason": "operator requested retry"}, attempts=0)
            self.event(gid, "manual_retry", {})


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--project", type=Path, default=Path(__file__).resolve().parent)
    parser.add_argument("--db", type=Path, default=None)
    parser.add_argument("--mode", choices=("sim", "observe"), default="sim")
    parser.add_argument("--inject-failure", default="")
    subs = parser.add_subparsers(dest="action", required=True)
    sub = subs.add_parser("submit")
    sub.add_argument("kind", choices=KINDS)
    sub.add_argument("--params", default="{}")
    sub.add_argument("--priority", type=int, default=5)
    sub = subs.add_parser("status")
    sub.add_argument("goal", nargs="?")
    subs.add_parser("tick")
    sub = subs.add_parser("serve")
    sub.add_argument("--interval", type=float, default=2)
    sub.add_argument("--monitor", type=float, help="periodically schedule read-only diagnostics")
    for cmd in ("cancel", "retry", "attach-run", "stage-rtk", "attach-rtk"):
        sub = subs.add_parser(cmd)
        sub.add_argument("goal")
        if cmd == "attach-run":
            sub.add_argument("run_id")
    args = parser.parse_args()
    os.umask(0o077)
    project = args.project.resolve()
    # Use the installed runtime and existing supervisor client, not a
    # second instance of PL or additional serial/camera ownership.
    # Avoid silently selecting a different project's supervisor runtime.
    original = os.environ.get("ROVER_PROJECT_DIR")
    require(not original or Path(original).resolve() == project,
            "project path differs from ROVER_PROJECT_DIR")
    os.environ["ROVER_PROJECT_DIR"] = str(project)
    runtime = Path(os.environ.get("ROVER_RUNTIME_DIR", str(project / ".robot_runtime"))).resolve()
    sys.path.insert(0, str(project))
    db_path = args.db or runtime / "goal_coordinator" / (args.mode + ".sqlite3")
    require(not args.inject_failure or args.mode == "sim", "fault injection only in sim")
    engine = Coordinator(db_path, Sim(args.inject_failure) if args.mode == "sim" else Observer(), runtime)
    try:
        if args.action == "submit":
            print(encode({"goal_id": engine.submit(args.kind, json.loads(args.params), args.priority)}))
        elif args.action == "status":
            print(json.dumps(engine.status(args.goal), indent=2, allow_nan=False))
        elif args.action == "tick":
            print(encode({"updated": engine.tick(), "external": engine.poll_all()}))
        elif args.action == "serve":
            require(number(args.interval, .5, 60), "interval .5..60")
            while True:
                if args.monitor:
                    engine.periodic(args.monitor)
                result = engine.tick()
                external = engine.poll_all()
                if result or external:
                    print(encode({"updated_goal": result["id"] if result else None,
                                  "state": result["state"] if result else None,
                                  "external": [(r["id"], r["state"]) for r in external]}), flush=True)
                time.sleep(args.interval)
        elif args.action == "cancel":
            engine.cancel(args.goal)
        elif args.action == "retry":
            engine.retry(args.goal)
        elif args.action == "attach-run":
            print(encode(engine.attach(args.goal, args.run_id)))
        elif args.action == "attach-rtk":
            print(encode(engine.attach_rtk(args.goal)))
        elif args.action == "stage-rtk":
            require(sys.stdin.isatty(), "stage-rtk requires a local operator terminal")
            g=engine.get(args.goal)
            print(json.dumps(g["plan"].get("legacy_mission"),indent=2))
            require(input("Type STAGE to load the exact mission (no motion): ")=="STAGE","cancelled")
            print(encode(engine.stage_rtk(args.goal)))
    finally:
        engine.close()


if __name__ == "__main__":
    try:
        main()
    except (ValueError, OSError, sqlite3.Error, ImportError) as exc:
        print("ERROR:", exc, file=sys.stderr)
        sys.exit(1)
    except KeyboardInterrupt:
        sys.exit(0)

