"""Execute mission.json goto tasks with the existing reviewed local controllers.

One worker owns mission advancement; Hermes plans, watches and proposes recovery.
No new actuator access, approval bypass, shell execution or generated-code execution.
"""
import secrets
import threading
import time

from . import operator_store as ops, tools as core, advanced_tools as adv
from . import autonomy_tools as local, gps_navigation_tools as outdoor
from .advanced_tools import handler, unpack
from autonomy_envelope import require
import mission_navigation as policy

POLL = .5
MAX_RECOVERIES = 2
WAIT_REVIEW_S = 300
MAX_CHILD_S = 330


def bridge(cmd, **fields):
    return core._bridge_call_require_ack({"cmd": cmd, **fields})


def path(key, folder="mission_navigation_runs"):
    return ops.plan_path(key, folder)


def now():
    return time.time()


class Executor:
    def __init__(self, key, mission_id, token):
        self.key, self.mission_id, self.token = key, mission_id, token
        self.doc = {"run_id": key, "mission_id": mission_id, "state": "starting", "events": []}
        self.child = None

    def record(self, state=None, **fields):
        if state is not None and state != self.doc.get("state"):
            self.doc["events"] = (self.doc["events"] + [
                {"at": now(), "state": state, "task_id": self.doc.get("task_id"),
                 "reason": str(fields.get("reason", ""))[:500]}])[-50:]
            self.doc["state"] = state
        if state is None and not fields and now() - self.doc.get("updated_at", 0) < 2:
            return
        self.doc.update(fields, updated_at=now())
        ops.write(path(self.key), self.doc)

    def progress(self):
        ops.authorize(self.token)
        return policy.bound(bridge("mission_get_progress"), self.key, self.mission_id)

    def step(self, p, operation):
        task = p["current_task"]
        return bridge("mission_nav_step", owner=self.key, mission_id=self.mission_id,
                      index=p["current_index"], task_id=task["id"], operation=operation)

    def stopped(self):
        # Terminal receipts can be written before the child releases its action lock.
        try:
            with ops.action_lock():
                s = bridge("get_status")
                return s.get("last_cmd") == "S" and s.get("drive_pending") is False
        except ops.Busy:
            return False

    def preview(self, selected, *, detour=False):
        source, goal, radius = selected["source"], selected["goal"], selected["radius_m"]
        if source == "rtk_gps":
            cfg, _ = outdoor.config()
            if radius is not None:
                require(cfg["arrival_radius_m"] <= radius, "configured GPS arrival radius exceeds mission radius")
            if detour:
                fix = bridge("get_gps")
                require(outdoor.gpsnav.gps_ready(fix, cfg), "fresh RTK required")
                policy.short_detour(selected, [fix["lat"], fix["lon"]])
            return unpack(outdoor.robot_plan_gps_navigation(goal))
        data, pose, _ = adv.navigation_context()
        require(data["map_id"] == goal["map_id"], "wrong RTAB-Map map")
        if detour:
            policy.short_detour(selected, [pose["x_m"], pose["y_m"]])
        params = {"goal": {k: goal[k] for k in ("x_m", "y_m", "yaw_deg")}}
        if radius is not None:
            require(radius >= .02, "mission radius smaller than controller minimum")
            params["tolerance_m"] = min(.1, radius)
        preview = local.propose("Mission waypoint" if not detour else "AI recovery detour",
                                {"node": "skill", "skill": "goto_pose", "parameters": params})
        require(not preview.get("blockers"), str(preview.get("blockers")))
        return preview

    def grant_ready(self, source, preview):
        plan = ops.load_plan(preview["plan_id"])
        require(plan["plan_sha256"] == preview["plan_sha256"], "preview changed")
        folder = "gps_navigation_grants" if source == "rtk_gps" else "task_grants"
        grant = ops.read(ops.plan_path(plan["plan_id"], folder), {})
        return (grant.get("plan_sha256") == plan["plan_sha256"]
                and plan["created_at"] <= grant.get("reviewed_at", 0) <= now())

    def dispatch(self, source, preview):
        args = {"control_token": self.token, "operator_confirmed": True}
        if source == "rtk_gps":
            return unpack(outdoor.robot_execute_gps_navigation({**args, "plan_id": preview["plan_id"]}))
        return unpack(local.robot_execute_task({**args, "task_plan_id": preview["plan_id"], "dry_run": False}))

    def receipt(self, source, key):
        if source == "rtk_gps":
            return ops.read(outdoor.run_path(key), {})
        return ops.read(local.run_file(key), {})

    def leg(self, selected, *, detour=False):
        source = selected["source"]
        self.progress()
        preview = self.preview(selected, detour=detour)
        self.record("awaiting_review", source=source, goal=selected["goal"],
                    preview=preview, recovery_detour=detour, child_run_id=None,
                    reason="independent local grant required")
        deadline = time.monotonic() + WAIT_REVIEW_S
        while time.monotonic() < deadline:
            self.progress()
            if self.grant_ready(source, preview):
                break
            self.record()
            time.sleep(POLL)
        else:
            raise ValueError("route review expired")
        # The original controllers consume/validate the exact grant, lease,
        # current motion epoch, localization, arm park, battery and clearance.
        self.progress()
        result = self.dispatch(source, preview)
        child = result.get("run_id")
        require(isinstance(child, str), "child run not accepted")
        self.child = child
        self.record("navigating", child_run_id=child, reason=None)
        deadline = time.monotonic() + MAX_CHILD_S
        latest = {}
        while time.monotonic() < deadline:
            self.progress()
            latest = self.receipt(source, child)
            state = latest.get("state")
            if state in ("arrived", "handoff_required", "stopped", "done", "needs_help", "cancelled", "refused"):
                if self.stopped():
                    self.child = None
                    return latest
            elif latest and now() - latest.get("updated_at", 0) > 10:
                raise ValueError("child status stale; stop and inspect")
            if now() - self.doc.get("updated_at", 0) >= 2:
                self.record(child=latest)
            time.sleep(POLL)
        raise ValueError("child executor timed out or stop unconfirmed")

    def evidence(self):
        """Bounded live diagnostic snapshot while the robot is stopped."""
        samples = {}
        for cmd in ("get_navigation_source", "get_gps", "check_clearance", "get_status"):
            try:
                samples[cmd] = bridge(cmd)
            except Exception as exc:
                samples[cmd] = {"unavailable": str(exc)[:200]}
        try:
            data, pose, _ = adv.navigation_context()
            samples["map_pose"] = {"map_id": data["map_id"], **{k: pose.get(k) for k in
                                    ("x_m", "y_m", "yaw_deg", "timestamp", "tracking_ok")}}
        except Exception as exc:
            samples["map_pose"] = {"unavailable": str(exc)[:200]}
        return samples

    def help(self, reason, attempt):
        # Failed or ambiguous navigation does not auto-advance a mission task.
        case = secrets.token_hex(16)
        entry = {"case_id": case, "task_id": self.doc["task_id"],
                 "at": now(), "reason": str(reason)[:500], "source": self.doc.get("source"),
                 "child": self.doc.get("child"), "evidence": self.evidence()}
        self.record("needs_help", case_id=case, reason=str(reason)[:500],
                    cases=(self.doc.get("cases", []) + [entry])[-10:],
                    attempts=attempt, next_action="Inspect GPS/pose/depth/image; propose retry or short detour, or pause/cancel.")
        req_path = path(case, "mission_navigation_requests")
        while True:
            self.progress()
            req = ops.read(req_path)
            if req:
                req_path.unlink()
                require(req.get("case_id") == case and req.get("run_id") == self.key,
                        "recovery request mismatch")
                entry["proposal"] = {"reason": req["reason"], "detour": req.get("detour")}
                self.record(cases=self.doc["cases"])
                return req
            self.record()
            time.sleep(POLL)

    def run(self):
        try:
            while True:
                p = self.progress()
                task = p.get("current_task")
                if p["mission_status"] == "completed" or task is None:
                    self.record("completed", reason=None)
                    return
                self.record("planning", task_id=task["id"], task_index=p["current_index"],
                            child=None, preview=None, attempts=0, case_id=None, reason=None)
                if task.get("type") != "goto":
                    self.record("action_required", reason="AI must handle this non-navigation task with its existing reviewed tools")
                    return
                self.step(p, "start")
                attempts = 0
                map_only = False
                detour = None
                while True:
                    try:
                        state = bridge("get_navigation_source")
                        selected = (policy.recovery_goal(detour, state) if detour is not None
                                    else policy.select(task, state, map_only=map_only))
                        receipt = self.leg(selected, detour=detour is not None)
                        self.record(child=receipt)
                        if policy.terminal_success(selected["source"], receipt):
                            if detour is not None:
                                detour = None
                                self.record("planning", reason="detour completed; replan original destination")
                                continue
                            self.step(p, "arrived")
                            self.record("waypoint_done", reason="verified child arrival")
                            break
                        if (selected["source"] == "rtk_gps" and receipt.get("state") == "handoff_required"
                                and detour is None and not map_only):
                            # Stop already confirmed. One automatic re-preview in
                            # the mapped frame, still with independent review.
                            map_only = True
                            self.record("planning", reason="GPS lost; try surveyed RTAB-Map destination")
                            continue
                        reason = receipt.get("reason") or receipt.get("state")
                    except policy.MissionChanged:
                        raise
                    except Exception as exc:
                        if self.child is not None:
                            raise  # uncertain child: fail closed, do not offer motion
                        reason = str(exc)
                    if attempts >= MAX_RECOVERIES:
                        self.record("recovery_exhausted", reason=reason, attempts=attempts)
                        return
                    req = self.help(reason, attempts)
                    attempts += 1
                    detour = req.get("detour")
                    map_only = False  # re-evaluate current source for a fresh route
                    self.record("planning", attempts=attempts, recovery_reason=req["reason"])
        except policy.MissionChanged as exc:
            self.record("interrupted", reason=str(exc))
        except Exception as exc:
            self.record("interrupted", reason=str(exc)[:500])
        finally:
            if self.child is not None:
                try:
                    require(bridge("stop").get("msg") == "ack", "stop unconfirmed")
                except Exception as exc:
                    self.record("interrupted", reason="stop unconfirmed: " + str(exc)[:300])
            try:
                bridge("mission_nav_release", owner=self.key)
            except Exception:
                # Persistent claim intentionally blocks unattended restart.
                self.record("interrupted", reason="mission claim release unconfirmed; pause/cancel and inspect")


@handler
def robot_mission_navigation_start(args):
    require(args.get("operator_confirmed") is True, "explicit supervised mission start required")
    token = args["control_token"]
    ops.authorize(token)
    require(ops.lease(), "active control lease required")
    with ops.action_lock():
        st = bridge("get_status")
        require(st.get("last_cmd") == "S" and st.get("drive_pending") is False
                and st.get("mode") == "MANUAL", "start only from stopped MANUAL")
        key = secrets.token_hex(16)
        p = bridge("mission_nav_claim", owner=key)
        job = Executor(key, p["mission_id"], token)
        try:
            job.record()
        except Exception:
            bridge("mission_nav_release", owner=key)
            raise
    try:
        threading.Thread(target=job.run, daemon=True).start()
    except Exception:
        bridge("mission_nav_release", owner=key)
        raise
    return job.doc.copy()


@handler
def robot_mission_navigation_status(args):
    if not args.get("run_id"):
        p = bridge("mission_get_progress")
        key = p.get("navigation_owner")
        return {"mission": p, "run": robot_status(key) if key else None}
    return robot_status(args["run_id"])


def robot_status(key):
    doc = ops.read(path(key))
    require(doc, "unknown mission navigation run")
    if doc.get("state") in ("starting", "planning", "awaiting_review", "navigating", "needs_help", "waypoint_done") and now()-doc.get("updated_at", 0) > 10:
        return {**doc, "state": "status_stale", "reason": "executor heartbeat stale; pause/cancel, verify stop, inspect before restart"}
    return doc


@handler
def robot_mission_navigation_recover(args):
    token = args["control_token"]
    ops.authorize(token)
    key, case = args["run_id"], args["case_id"]
    require(isinstance(args.get("reason"), str) and 1 <= len(args["reason"].strip()) <= 500,
            "explain the evidence and proposed recovery")
    with ops.action_lock():
        doc = robot_status(key)
        policy.bound(bridge("mission_get_progress"), key, doc["mission_id"])
        require(doc.get("state") == "needs_help" and doc.get("case_id") == case,
                "recovery case no longer active")
        require(doc.get("attempts", MAX_RECOVERIES) < MAX_RECOVERIES, "recovery limit reached")
        if args.get("detour") is not None:
            policy.recovery_goal(args["detour"], bridge("get_navigation_source"))
        req = path(case, "mission_navigation_requests")
        require(not req.exists(), "recovery already submitted")
        ops.write(req, {"run_id": key, "case_id": case, "reason": args["reason"], "detour": args.get("detour")})
    return {"state": "recovery_requested", "case_id": case,
            "execution_allowed": False, "note": "New route will be previewed and must receive its own independent local grant."}
