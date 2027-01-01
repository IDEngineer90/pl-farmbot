"""Reviewed GPS waypoint runs, using PL's existing single-owner 300 ms motion window."""
import secrets
import threading
import time

from . import operator_store as ops, tools as core, advanced_tools as adv
from .advanced_tools import handler
from .arm_state import ARM_STATE
from .autonomy_tools import battery
from autonomy_envelope import check_config, arm_parked, require, check_goal
import hybrid_navigation as gpsnav
from mission_navigation import ProgressWatch


def bridge(cmd, **kw):
    return core._bridge_call_require_ack({"cmd": cmd, **kw})


def config():
    cfg = gpsnav.checked_config(ops.read(adv.PROJECT / "gnss_navigation_config.json"))
    env = ops.read(adv.PROJECT / "autonomy_envelope.json")
    check_config(env, time.time())
    return cfg, env


def check_platform(env, epoch=None):
    st = bridge("get_status")
    require(st.get("gps_navigation_live") is True and st.get("native_rgbd") is True
            and st.get("phase4_live") is True and st.get("first_map_live") is False
            and st.get("mode") == "MANUAL" and st.get("precision") is env["precision"]
            and st.get("last_cmd") == "S" and st.get("drive_pending") is False
            and st.get("maintenance_mode") is False and st.get("metric_active") is False
            and st.get("obstacle_tripped") is False and st.get("scan_hold") is None
            and isinstance(st.get("motion_epoch"), str)
            and (epoch is None or st["motion_epoch"] == epoch),
            "GPS motion not commissioned, stopped, or available")
    return st


def check_arm(env, generation=None):
    require(ARM_STATE.get() == "READY" and not core._ARM_MAINTENANCE
            and (generation is None or core._arm_stop_generation == generation)
            and arm_parked(core._checked_snapshot(), env),
            "parked arm required")


@handler
def robot_plan_gps_navigation(args):
    goal = [args.get("lat"), args.get("lon")]
    fallback = args.get("fallback_goal")
    if fallback is not None:
        require(isinstance(fallback, dict) and isinstance(fallback.get("map_id"), str)
                and bool(fallback["map_id"]), "fallback requires an explicit surveyed map_id")
        check_goal({"goal": {k: fallback.get(k) for k in ("x_m", "y_m", "yaw_deg")}})
        require(set(fallback) == {"map_id", "x_m", "y_m", "yaw_deg"}, "invalid fallback goal")
    with ops.action_lock(), core._arm_transaction_lock:
        cfg, env = config()
        require(ops.lease(), "active control lease required")
        st = check_platform(env)
        check_arm(env)
        battery(env)
        gps = bridge("get_gps")
        start = [gps["lat"], gps["lon"]]
        require(gpsnav.gps_ready(gps, cfg), "fresh RTK-fixed and reviewed GNHPR heading required")
        require(gpsnav.inside_fence(start, cfg) and gpsnav.inside_fence(goal, cfg)
                and gpsnav.distance(start, goal) <= env["max_distance_m"],
                "GPS goal outside configured fence or travel budget")
        plan = ops.make_plan(dict(kind="gps_navigation", goal=goal, start=start,
                                  gps_config=cfg, envelope=env,
                                  epoch=st["motion_epoch"], arm_epoch=core._arm_stop_generation,
                                  lease_digest=ops.digest(ops.lease()), fallback_goal=fallback))
        return dict(plan_id=plan["plan_id"], plan_sha256=plan["plan_sha256"],
                    goal=goal, distance_m=gpsnav.distance(start, goal), fallback_goal=fallback,
                    execution_allowed=False, requires_local_review=True)


def run_path(run_id):
    return ops.plan_path(run_id, "gps_navigation_runs")


def ticket(plan, run_id, code):
    token = secrets.token_hex(16)
    ops.write(ops.ROOT / "motion_ticket.json", dict(
        ticket=token, code=code, gps_outdoor=True, gps_goal=plan["goal"],
        gps_config=plan["gps_config"], epoch=plan["epoch"],
        issued=time.monotonic(), run_id=run_id))
    require(bridge("phase4_step", ticket=token).get("msg") == "ack",
            "GPS pulse not acknowledged")


def run(plan, token, run_id, ready):
    receipt = dict(run_id=run_id, state="starting", source="rtk_gps", goal=plan["goal"])
    def record(**fields):
        receipt.update(fields, updated_at=time.time())
        ops.write(run_path(run_id), receipt)
    owns_motion = False
    try:
        with ops.action_lock(), core._arm_transaction_lock:
            try:
                cfg, env = config()
                require(plan == ops.load_plan(plan["plan_id"]), "plan changed")
                require(ops.digest(ops.lease()) == plan["lease_digest"], "lease changed")
                ops.authorize(token)
                require(cfg == plan["gps_config"] and env == plan["envelope"], "configuration changed")
                check_platform(env, plan["epoch"])
                check_arm(env, plan["arm_epoch"])
                battery(env)
                gps = bridge("get_gps")
                require(gpsnav.gps_ready(gps, cfg) and gpsnav.distance(
                    plan["start"], [gps["lat"], gps["lon"]]) <= .25, "GPS start changed; re-preview")
                grant_path = ops.plan_path(plan["plan_id"], "gps_navigation_grants")
                grant = ops.read(grant_path, {})
                require(grant.get("plan_sha256") == plan["plan_sha256"]
                        and plan["created_at"] <= grant.get("reviewed_at", 0) <= time.time(),
                        "local AUTHORIZE GPS grant required")
                grant_path.unlink()
                ops.plan_path(plan["plan_id"], "plans").unlink()
                owns_motion = True
                record(state="running")
                ready.set()
                deadline = time.monotonic() + env["max_duration_s"]
                travel = 0.0
                previous = plan["start"]
                progress = ProgressWatch()
                while time.monotonic() < deadline:
                    ops.authorize(token)
                    require(ops.digest(ops.lease()) == plan["lease_digest"], "lease changed")
                    require(config() == (cfg, env), "configuration changed")
                    check_platform(env, plan["epoch"])
                    check_arm(env, plan["arm_epoch"])
                    battery(env)
                    try:
                        gps = bridge("get_gps")
                    except Exception:
                        gps = None
                    if not gpsnav.gps_ready(gps, cfg):
                        record(state="handoff_required", reason="gps_unavailable")
                        break
                    point = [gps["lat"], gps["lon"]]
                    travel += gpsnav.distance(previous, point)
                    previous = point
                    require(travel < env["max_distance_m"], "GPS distance budget reached")
                    depth = bridge("check_clearance", clearance_m=cfg["clearance_m"])
                    code, reason = gpsnav.decision(gps, cfg, plan["goal"], depth)
                    remaining = gpsnav.distance(point, plan["goal"])
                    record(distance_m=remaining, travel_m=travel, reason=reason)
                    if code != "S" and progress.blocked(time.monotonic(), remaining):
                        record(state="stopped", reason="no_waypoint_progress")
                        break
                    if code == "S":
                        record(state="arrived" if reason == "arrived" else "stopped")
                        break
                    require(time.monotonic() + .25 < deadline, "GPS deadline reached")
                    # Stop-and-observe pulses. No motor command survives a slow arm
                    # read, agent timeout, lost serial link, or failed next ticket.
                    try:
                        ticket(plan, run_id, code)
                        time.sleep(.10)
                        ticket(plan, run_id, "S")
                    except Exception:
                        try:
                            gps = bridge("get_gps")
                        except Exception:
                            gps = None
                        if not gpsnav.gps_ready(gps, cfg):
                            record(state="handoff_required", reason="gps_unavailable")
                            break
                        raise
                    time.sleep(.05)
                else:
                    record(state="stopped", reason="duration_limit")
            finally:
                if owns_motion:
                    # Stop while still holding the action lock. Invalidate
                    # old tickets/epoch before a different controller may start.
                    try:
                        require(bridge("stop").get("msg") == "ack", "stop not acknowledged")
                    except Exception:
                        record(state="stopped", reason="stop_ack_unavailable")
                    if receipt.get("state") == "handoff_required":
                        try:
                            st = bridge("get_navigation_source")
                            record(next_source="rtabmap" if st.get("rtabmap_ready") else "unavailable",
                                   next_action="Replan a reviewed local-map goal; never reinterpret GPS coordinates.")
                            fallback = plan.get("fallback_goal")
                            if st.get("rtabmap_ready") and fallback:
                                data, _, _ = adv.navigation_context()
                                require(data["map_id"] == fallback["map_id"], "wrong fallback map")
                                from .autonomy_tools import propose
                                preview = propose("GPS-denied fallback", dict(node="skill", skill="goto_pose",
                                    parameters={"goal":{k: fallback[k] for k in ("x_m","y_m","yaw_deg")}}))
                                record(fallback_preview=preview, next_action="Review and execute mapped fallback plan.")
                        except Exception as exc:
                            record(fallback_error=str(exc), next_action="Remain stopped; inspect local map and goal.")
    except Exception as exc:
        record(state="stopped", reason=str(exc))
    finally:
        ready.set()


@handler
def robot_execute_gps_navigation(args):
    require(args.get("operator_confirmed") is True, "operator confirmation required")
    plan = ops.load_plan(args["plan_id"])
    require(plan.get("kind") == "gps_navigation", "GPS plan required")
    ops.authorize(args["control_token"])
    run_id = secrets.token_hex(16)
    ready = threading.Event()
    threading.Thread(target=run, args=(plan, args["control_token"], run_id, ready), daemon=True).start()
    ready.wait()
    return ops.read(run_path(run_id))


@handler
def robot_get_gps_navigation_status(args):
    if args.get("run_id"):
        info = ops.read(run_path(args["run_id"]), {"state": "unknown"})
        if info.get("state") == "running" and time.time() - info.get("updated_at", 0) > 5:
            return {**info, "state":"status_stale", "note":"Do not resume; verify stop and executor state."}
        return info
    st = bridge("get_navigation_source")
    return {"navigation_source": st.get("navigation_source"), "rtabmap_ready": st.get("rtabmap_ready"),
            "gps_navigation_live": st.get("gps_navigation_live"),
            "note": "Preferred source for a new route, not automatic movement authority."}
