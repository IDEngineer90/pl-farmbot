"""Hermes entry points for the local, independently reviewed first-map pilot."""
import math
import secrets
import threading
import time

from . import operator_store as ops, tools as core, advanced_tools as adv
from .advanced_tools import handler
from .arm_state import ARM_STATE
from autonomy_envelope import require, arm_parked
from mapping import first_map as survey, clearance
from mapping.frame_feed import runtime_dir
from robot_trajectory import fingerprint


def bridge(cmd, **kw):
    return core._bridge_call_require_ack({"cmd": cmd, **kw})


def config():
    return survey.config(adv.PROJECT, time.time())


def platform(files, epoch=None, stopped=True):
    st = bridge("get_status")
    require(
        st.get("native_rgbd") is True and st.get("first_map_live") is True
        and st.get("phase4_live") is False and st.get("mode") == "MANUAL"
        and st.get("precision") is files["autonomy_envelope"]["precision"]
        and st.get("maintenance_mode") is False and st.get("metric_active") is False
        and st.get("obstacle_tripped") is False and st.get("scan_hold") is None
        and (not stopped or (
            st.get("last_cmd") == "S" and st.get("drive_pending") is False))
        and isinstance(st.get("motion_epoch"), str) and bool(st["motion_epoch"])
        and (epoch is None or st["motion_epoch"] == epoch),
        "first-map PL disabled, busy, stopped by operator, or obstructed",
    )
    return st


def arm(files, generation=None):
    require(
        ARM_STATE.get() == "READY" and not core._ARM_MAINTENANCE
        and (generation is None or core._arm_stop_generation == generation)
        and arm_parked(core._checked_snapshot(), files["autonomy_envelope"]),
        "arm/carriage not in reviewed park",
    )


def battery(files):
    from .autonomy_tools import battery as check
    check(files["autonomy_envelope"])


def observation(files, binding=None, after=None):
    # Only while stopped: tolerate atomic-pair publication races, not motion.
    until = time.monotonic() + .5
    while True:
        pose = survey.read(ops.ROOT / "mapping_status.json")
        survey.pose_ok(pose, files, time.time())
        if binding is not None:
            survey.linked(pose, binding)
        require(
            (runtime_dir() / "capture.enabled").read_text().strip() == pose["native_session"],
            "mapping session no longer active",
        )
        data = survey.read(ops.ROOT / "local_map.json")
        sweep = survey.read(ops.ROOT / "depth_sweep.json")
        now = time.time()
        if (all(pose.get(k) == data.get(k) for k in (
                "native_session", "camera_session", "sequence", "timestamp", "grid_timestamp"))
                and (after is None or pose["timestamp"] > after)
                and sweep.get("native_session") == pose["native_session"]
                and sweep.get("camera_session") == pose["camera_session"]
                and isinstance(sweep.get("timestamp"), (int, float))
                and 0 <= now - sweep["timestamp"] <= .25
                and (after is None or sweep["timestamp"] > after)):
            return pose, data, sweep
        require(time.monotonic() < until, "no fresh synchronized survey observation")
        time.sleep(.02)


def binding(pose):
    return dict(
        native_session=pose["native_session"], camera_session=pose["camera_session"],
        map_id=pose["map_id"], x_m=pose["x_m"], y_m=pose["y_m"],
        yaw_deg=pose["yaw_deg"], distance_start=pose["distance_travelled_m"],
        rotation_start=pose["rotation_travelled_deg"],
    )


def check_start(plan, pose):
    require(
        math.hypot(pose["x_m"] - plan["x_m"], pose["y_m"] - plan["y_m"]) <= .05
        and abs(math.remainder(pose["yaw_deg"] - plan["yaw_deg"], 360)) <= 5
        and 0 <= pose["distance_travelled_m"] - plan["distance_start"] <= .05
        and 0 <= pose["rotation_travelled_deg"] - plan["rotation_start"] <= 5,
        "robot moved since first-map preview",
    )


@handler
def robot_first_map_readiness(args):
    require(not args, "no arguments expected")
    result = {"execution_allowed": False, "blockers": [], "sweep": {},
              "lease_active": bool(ops.lease()), "arm_state": ARM_STATE.get()}
    issues = result["blockers"]
    if not result["lease_active"]:
        issues.append("no active control lease")
    if result["arm_state"] != "READY":
        issues.append("arm not ready")
    try:
        pose = ops.read(ops.ROOT / "mapping_status.json", {})
        result["mapping"] = {k: pose.get(k) for k in (
            "mode", "map_id", "native_session", "tracking", "verified", "reason")}
        sweep = ops.read(ops.ROOT / "depth_sweep.json", {})
        for code in "FLR":
            try:
                clearance.require_sweep(sweep, pose, code, time.time())
                result["sweep"][code] = "clear"
            except (ValueError, TypeError, KeyError):
                result["sweep"][code] = "blocked, unseen or stale"
        if "clear" not in result["sweep"].values():
            issues.append("no freshly observed direction")
    except Exception as exc:
        issues.append("mapping: " + str(exc))
    try:
        files = config()
        platform(files)
        battery(files)
        pose, data, sweep = observation(files)
        active = dict(**binding(pose),
                      expires_at=time.time() + files["autonomy_envelope"]["max_duration_s"])
        direction = survey.select(data, pose, survey.available(pose, sweep, files, active,
                                  time.time()), [], files, time.time())
        if direction is None:
            issues.append("no direction within measured clearance and fence")
        result["candidate_direction"] = direction
    except Exception as exc:
        issues.append(str(exc))
    result["note"] = "Diagnostic only; independent review, verified park and physical coverage required."
    return result


@handler
def robot_plan_first_map(args):
    require(not args, "no arguments expected")
    with ops.action_lock(), core._arm_transaction_lock:
        files = config()
        require(ops.lease(), "acquire control before first-map preview")
        st = platform(files)
        arm(files)
        battery(files)
        pose, data, sweep = observation(files)
        start = binding(pose)
        env = files["autonomy_envelope"]
        limit = {**start, "expires_at": time.time() + env["max_duration_s"]}
        choices = survey.available(pose, sweep, files, limit, time.time())
        direction = survey.select(data, pose, choices, [], files, time.time())
        require(direction is not None, "no freshly cleared survey direction; inspect coverage and stopping envelope")
        plan = ops.make_plan(dict(
            kind="first_map_survey", **start, configs=survey.signature(files),
            lease_digest=fingerprint(ops.lease()), epoch=st["motion_epoch"],
            arm_epoch=core._arm_stop_generation, first_direction=direction,
        ))
        return dict(plan_id=plan["plan_id"], plan_sha256=plan["plan_sha256"],
                    map_id=plan["map_id"], first_direction=direction, limits=env,
                    execution_allowed=False, requires_local_review=True)


class SurveyRun:
    def __init__(self, plan, token):
        self.plan, self.token = plan, token
        self.key = secrets.token_hex(16)
        self.path = ops.plan_path(self.key, "first_map_runs")
        self.cancel = ops.plan_path(self.key, "first_map_cancels")
        self.receipt = dict(run_id=self.key, plan_id=plan["plan_id"],
                            map_id=plan["map_id"], state="starting", verified=False,
                            committed=False, observations=[], reason="")
        self.ready = threading.Event()
        self.error = None

    def record(self, **kw):
        self.receipt.update(kw, updated_at=time.time())
        ops.write(self.path, self.receipt)

    def check(self, stopped=True):
        require(not self.cancel.exists(), "survey cancelled")
        require(time.monotonic() < self.deadline, "survey deadline reached")
        ops.authorize(self.token)
        require(ops.lease() and fingerprint(ops.lease()) == self.plan["lease_digest"],
                "control lease changed")
        files = config()
        require(survey.signature(files) == self.plan["configs"], "configuration changed")
        platform(files, self.plan["epoch"], stopped)
        battery(files)
        arm(files, self.plan["arm_epoch"])
        return files

    def ticket(self, code):
        ticket = secrets.token_hex(16)
        ops.write(ops.ROOT / "motion_ticket.json", dict(
            ticket=ticket, code=code, native_session=self.plan["native_session"],
            first_map=True, epoch=self.plan["epoch"], issued=time.monotonic(),
            run_id=self.key,
        ))
        require(bridge("phase4_step", ticket=ticket).get("msg") == "ack",
                "first-map motion not acknowledged")

    def stop(self):
        require(bridge("stop").get("msg") == "ack", "platform stop not acknowledged")

    def close_map(self):
        token = self.plan["native_session"]
        require((runtime_dir() / "capture.enabled").read_text().strip() == token,
                "mapper closed or changed before save")
        (runtime_dir() / ("stop." + token)).touch()
        until = time.monotonic() + 20
        while time.monotonic() < until:
            status = survey.read(ops.ROOT / "mapping_status.json")
            require(status.get("native_session") == token, "mapping session changed during close")
            if status.get("closed") is True:
                require(status.get("committed") is True, "mapper did not commit database")
                return
            time.sleep(.1)
        raise ValueError("mapping database close not confirmed")

    def run(self):
        require(self.plan == ops.load_plan(self.plan["plan_id"]), "plan changed")
        ops.authorize(self.token)
        grant_path = ops.plan_path(self.plan["plan_id"], "first_map_grants")
        grant = ops.read(grant_path, {})
        require(grant.get("plan_sha256") == self.plan["plan_sha256"]
                and self.plan["created_at"] <= grant.get("reviewed_at", 0) <= time.time(),
                "local AUTHORIZE FIRST MAP grant required")
        files = config()
        env = files["autonomy_envelope"]
        self.deadline = time.monotonic() + env["max_duration_s"]
        self.check()
        pose, _, _ = observation(files, self.plan)
        check_start(self.plan, pose)
        active = dict(**binding(pose), run_id=self.key, epoch=self.plan["epoch"],
                      configs=self.plan["configs"], lease_digest=self.plan["lease_digest"],
                      expires_at=time.time() + env["max_duration_s"])
        grant_path.unlink()
        ops.plan_path(self.plan["plan_id"], "plans").unlink()
        ops.write(ops.ROOT / survey.ACTIVE, active)
        self.record(state="running")
        self.ready.set()
        history = []
        stalled = 0
        ended = "step limit reached"
        moved = False
        try:
            for _ in range(env["first_map_max_steps"]):
                if time.monotonic() + env["first_map_settle_s"] + .5 >= self.deadline:
                    ended = "time limit reached"
                    break
                self.check()
                before, data, sweep = observation(files, self.plan)
                choices = survey.available(before, sweep, files, active, time.time())
                code = survey.select(data, before, choices, history, files, time.time())
                if code is None:
                    ended = "no cleared direction within reviewed bounds"
                    break
                # A renewed authorization cannot skip the PL watchdog. Each
                # pulse is single-use and automatically expires in 300 ms.
                require(not self.cancel.exists(), "survey cancelled before dispatch")
                started = time.monotonic()
                self.ticket(code)
                time.sleep(survey.PULSE_S)
                self.ticket("S")
                stopped_at = time.time()
                duration = time.monotonic() - started
                time.sleep(env["first_map_settle_s"])
                self.check()
                after, _, _ = observation(files, self.plan, after=stopped_at)
                distance, rotation = survey.travel(after, active)
                delta_m = after["distance_travelled_m"] - before["distance_travelled_m"]
                delta_yaw = math.remainder(after["yaw_deg"] - before["yaw_deg"], 360)
                require(delta_m >= 0, "odometry reset")
                dx, dy = after["x_m"] - before["x_m"], after["y_m"] - before["y_m"]
                heading = math.radians(before["yaw_deg"])
                along = dx * math.cos(heading) + dy * math.sin(heading)
                require((code == "F" and along >= -.02 and abs(delta_yaw) <= 10)
                        or (code in ("L", "R") and delta_yaw * (1 if code == "L" else -1) >= -2),
                        "unexpected direction or rotation")
                progress = along > .002 if code == "F" else abs(delta_yaw) > .25
                if progress:
                    moved = True
                    stalled = 0
                else:
                    stalled += 1
                history.append((before["x_m"], before["y_m"], before["yaw_deg"]))
                self.receipt["observations"].append(dict(
                    code=code, pulse_elapsed_s=duration, commanded_sleep_s=survey.PULSE_S,
                    before=binding(before), after=binding(after),
                    estimated_translation_m=delta_m, estimated_yaw_deg=delta_yaw,
                ))
                self.record(distance_m=distance, rotation_deg=rotation)
                require(stalled < 3, "no repeatable motion observed; inspect calibration or stall")
            # Bounds and absence of a safe direction are normal partial-survey
            # endings, not proof of complete map coverage.
            self.stop()
            if moved:
                require(not self.cancel.exists(), "survey cancelled before save")
                self.close_map()
                self.record(state="saved_partial", committed=True, reason=ended)
            else:
                self.record(state="blocked", reason=ended + "; no motion verified; mapper left for review")
        except Exception as exc:
            reason = str(exc)
            try:
                self.stop()
            except Exception as err:
                reason += "; stop unconfirmed: " + str(err)
            self.record(state="stopped", reason=reason)
        finally:
            (ops.ROOT / survey.ACTIVE).unlink(missing_ok=True)

    def worker(self):
        try:
            with ops.action_lock(), core._arm_transaction_lock:
                self.run()
        except Exception as exc:
            self.error = str(exc)
            # If setup failed after writing the active receipt, it belongs
            # to this job only. Never stop or remove another job on lock refusal.
            try:
                if ops.read(ops.ROOT / survey.ACTIVE, {}).get("run_id") == self.key:
                    try:
                        self.stop()
                    finally:
                        (ops.ROOT / survey.ACTIVE).unlink(missing_ok=True)
            except Exception:
                pass  # hardware motion watchdog still expires
        finally:
            self.ready.set()


@handler
def robot_execute_first_map(args):
    require(set(args) == {"plan_id", "operator_confirmed", "control_token"}
            and args["operator_confirmed"] is True, "exact plan and confirmation required")
    plan = ops.load_plan(args["plan_id"])
    require(plan.get("kind") == "first_map_survey", "wrong plan kind")
    job = SurveyRun(plan, args["control_token"])
    threading.Thread(target=job.worker, daemon=True).start()
    job.ready.wait()
    require(job.error is None, job.error)
    return dict(run_id=job.key, state="accepted", execution_mode="first_map_survey")


@handler
def robot_get_first_map_progress(args):
    require(set(args) == {"run_id"}, "run ID required")
    result = ops.read(ops.plan_path(args["run_id"], "first_map_runs"))
    require(result is not None, "unknown survey run")
    if result["state"] == "running" and time.time() - result["updated_at"] > 10:
        result = dict(result, state="unknown", reason="executor status stale; inspect and stop")
    return result


@handler
def robot_cancel_first_map(args):
    require(set(args) == {"run_id"}, "run ID required")
    active = ops.read(ops.ROOT / survey.ACTIVE, {})
    require(active.get("run_id") == args["run_id"], "no matching first-map run")
    ops.write(ops.plan_path(args["run_id"], "first_map_cancels"), {"timestamp": time.time()})
    return dict(stop_requested=True, stop_acknowledged=bridge("stop").get("msg") == "ack")
