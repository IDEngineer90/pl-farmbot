"""Supervised autonomy. Only the local executor can issue PL motion tickets."""

import json
import math
import secrets
import threading
import time

from . import tools as core, advanced_tools as adv, operator_store as ops
from .advanced_tools import handler, unpack
from .arm_state import ARM_STATE
from arm_ik import ArmModel
import robot_navigation as nav
import robot_trajectory as traj
from autonomy_envelope import check_config, checked_grid, check_goal, inside_route, require
from goto_controller import GotoController, ARRIVED
import task_tree as bt
from slip_stall import SlipStallDetector, TRIP

NAV = {"goto_pose", "navigate_to_location"}
READ = {"inspect_robot", "locate_object"}


def localize():
    loc = ops.read(ops.ROOT / "localization.json", {})
    require(
        isinstance(loc, dict)
        and loc.get("verified") is True
        and all(
            nav.number(loc.get(k))
            for k in ("x_m", "y_m", "yaw_deg", "timestamp", "position_error_m")
        )
        and loc["position_error_m"] >= 0
        and loc.get("map_id")
        and 0 <= time.time() - loc["timestamp"] <= 2,
        "verified recent pose unavailable",
    )
    return loc


@handler
def robot_localize(args):
    try:
        return localize()
    except Exception as exc:
        return {"verified": False, "reason": str(exc)}


@handler
def robot_get_world_state(args):
    state = unpack(core.robot_get_state({}))
    state.update(
        localization=unpack(robot_localize({})),
        local_map=json.loads(adv.robot_get_local_map({})),
        active_task=ops.read(ops.ROOT / "active_task_run.json"),
    )
    return state


def model():
    return ArmModel(
        ops.read(adv.PROJECT / "trajectory_geometry.json"),
        (adv.PROJECT / "ar4_v8_defaults.json").read_bytes(),
    )


@handler
def arm_solve_ik(args):
    return model().solve(**args)


@handler
def arm_move_cartesian_line(args):
    if args.get("execute") is True:
        require(
            set(args) <= {"plan_id", "operator_confirmed", "control_token", "execute"},
            "execute the reviewed plan by ID only",
        )
        plan = ops.load_plan(args["plan_id"])
        require(plan.get("source") == "phase4_flange_line", "expected a Cartesian line plan")
        return unpack(adv.arm_execute_sequence(args))
    with ops.action_lock(), core._arm_transaction_lock:
        ops.authorize(args.get("control_token"))
        start = core._checked_snapshot()
        arm = model()
        require(arm.digest == start["config_sha256"], "arm configuration changed")
        path = arm.line(start["joints"], args["target_base_mm"], args.get("rpy_deg"))
        result = adv._new_sequence(
            {"waypoints": path, "speed": args.get("speed", 5)},
            source="phase4_flange_line",
            expected_start=start,
        )
        result["interpolation"] = "sampled flange poses, firmware joint motion between samples"
        return result


def status(skill):
    return {
        "registered": skill in adv.SKILLS or skill == "goto_pose",
        "physical": skill not in READ,
        "commissioned": skill in NAV | READ,
    }


def leaves(node):
    if node["node"] == "skill":
        yield node
    for child in node.get("children", []):
        yield from leaves(child)
    if "child" in node:
        yield from leaves(node["child"])


def validate(tree):
    ok, errors, count = bt.validate_tree(tree, status)
    require(ok, str(errors))

    def bounded(node):
        if node["node"] == "retry":
            require(
                all(l["skill"] not in NAV for l in leaves(node)),
                "no automatic retries of navigation",
            )
            require(node["child"]["node"] == "skill", "retry a single skill only")
        for child in node.get("children", []):
            bounded(child)

    bounded(tree)
    for leaf in leaves(tree):
        skill, p = leaf["skill"], leaf.get("parameters", {})
        if skill == "goto_pose":
            require(set(p) <= {"goal", "tolerance_m", "max_speed_mps"}, "unexpected goto parameter")
            check_goal(p)
        else:
            adv.skill_spec({"skill": skill, "parameters": p})
            if skill == "locate_object":
                require(
                    set(p) == {"object"}, "task lookup uses memory only, no wrist reconfiguration"
                )
            if skill == "navigate_to_location":
                require(set(p) == {"name"}, "expected stored name only")
            if skill == "inspect_robot":
                require(not p, "inspect_robot takes no parameters")
    return count


def read_project(name):
    return ops.read(adv.PROJECT / (name + ".json"), {})


def signature():
    return {
        key: ops.digest(read_project(name))
        for key, name in [
            ("envelope", "autonomy_envelope"),
            ("navigation", "navigation_config"),
            ("localizer", "localization_config"),
        ]
    }


def bridge(cmd, **kw):
    return core._bridge_call_require_ack({"cmd": cmd, **kw})


def propose(goal, tree):
    require(isinstance(goal, str) and 1 <= len(goal) <= 500, "task goal required")
    count = validate(tree)
    gaps, previews, places = [], [], {}
    epoch = None
    for leaf in leaves(tree):
        skill, p = leaf["skill"], leaf.get("parameters", {})
        if not status(skill)["commissioned"]:
            gaps.append(skill + " is simulation only")
        if skill in NAV:
            try:
                data, pose, cfg = adv.navigation_context()
                if skill == "navigate_to_location":
                    place = ops.read(adv.mem_path("locations", p["name"]))
                    require(place["map_id"] == data["map_id"], "map mismatch")
                    xy = place["xy_m"]
                    places[p["name"]] = xy
                else:
                    xy = [p["goal"]["x_m"], p["goal"]["y_m"]]
                previews.append(nav.route(data, pose, cfg, xy))
            except Exception as e:
                gaps.append(str(e))
    if previews:
        try:
            epoch = bridge("get_status")["motion_epoch"]
            check_config(read_project("autonomy_envelope"), time.time())
        except Exception as e:
            gaps.append(str(e))
    plan = ops.make_plan(
        dict(
            kind="phase4_task",
            goal=goal,
            tree=tree,
            lease=ops.public_lease(),
            epoch=epoch,
            arm_epoch=core._arm_stop_generation,
            places=places,
            preview_maps=[v["map_id"] for v in previews],
            **signature()
        )
    )
    return dict(
        task_plan_id=plan["plan_id"],
        plan_id=plan["plan_id"],
        plan_sha256=plan["plan_sha256"],
        tree=tree,
        node_count=count,
        preview_from_current_pose=previews,
        blockers=gaps,
        execution_allowed=False,
    )


@handler
def robot_plan_task(args):
    return propose(args["goal"], args["tree"])


def task_plan(pid):
    plan = ops.load_plan(pid)
    require(plan["kind"] == "phase4_task", "wrong plan kind")
    validate(plan["tree"])
    return plan


def battery(env):
    b = read_project("battery_state")
    require(
        nav.number(b.get("last_reading_ts"))
        and 0 <= time.time() - b["last_reading_ts"] <= 30
        and nav.number(b.get("soc_percent"))
        and env["min_soc_percent"] < b["soc_percent"] <= 100,
        "battery stale or below reserve",
    )


def guard(plan, token):
    ops.authorize(token)
    require(ops.lease() and plan["lease"] == ops.public_lease(), "active matching lease required")
    env = read_project("autonomy_envelope")
    check_config(env, time.time())
    require(
        all(plan[k] == v for k, v in signature().items()) and ops.digest(env) == plan["envelope"],
        "commissioning files changed",
    )
    cfg = read_project("localization_config")
    require(
        cfg.get("verified") is True
        and cfg["map_id"] == env["map_id"]
        and cfg["source"] == env["source"],
        "source not commissioned",
    )
    require(
        plan["arm_epoch"] == core._arm_stop_generation
        and ARM_STATE.get() == "READY"
        and not core._ARM_MAINTENANCE
        and core._arm.is_connected(),
        "arm stopped or unavailable",
    )
    st = bridge("get_status")
    require(
        plan["epoch"]
        and st.get("motion_epoch") == plan["epoch"]
        and st.get("phase4_live") is True
        and st.get("precision") is env["precision"]
        and st.get("mode") == "MANUAL"
        and st.get("maintenance_mode") is False
        and st.get("obstacle_tripped") is False,
        "platform stopped, disabled or mode changed",
    )
    battery(env)
    return env


def approval(plan, token):
    env = guard(plan, token)
    grant = ops.read(ops.plan_path(plan["plan_id"], "task_grants"), {})
    require(
        grant.get("plan_sha256") == plan["plan_sha256"]
        and plan["created_at"] <= grant["reviewed_at"] <= time.time(),
        "independent local task grant required",
    )
    data, pose, cfg = adv.navigation_context()
    safe = checked_grid(env, data, pose, cfg, time.time())
    require(bridge("get_status").get("last_cmd") == "S", "issue platform_stop before preview")
    snapshot = core._checked_snapshot()
    for key, expected in (("joints", "park_joints"), ("ext_axes", "park_ext_axes")):
        require(
            len(snapshot[key]) == len(env[expected])
            and all(abs(a - b) <= 0.1 for a, b in zip(snapshot[key], env[expected])),
            "arm/carriage outside commissioned park",
        )
    require(
        all(status(l["skill"])["commissioned"] for l in leaves(plan["tree"])),
        "uncommissioned physical skill",
    )
    targets = [l for l in leaves(plan["tree"]) if l["skill"] in NAV]
    require(
        plan["preview_maps"] == [env["map_id"]] * len(targets) and targets,
        "preview all navigation targets",
    )
    for l in targets:
        p = l["parameters"]
        if l["skill"] == "navigate_to_location":
            xy = plan["places"][p["name"]]
        else:
            goal, speed, _ = check_goal(p)
            require(
                env["drive_speed_mps"] <= speed <= env["max_speed_mps"],
                "speed outside measured envelope",
            )
            xy = [goal["x_m"], goal["y_m"]]
        require(nav.free(safe, nav.cell(data, xy)), "target outside allowed region")
    return env


@handler
def robot_auto_approve(args):
    # Diagnostic preflight. New observations must be checked again on dispatch.
    with ops.action_lock(), core._arm_transaction_lock:
        plan = task_plan(args["plan_id"])
        approval(plan, args.get("control_token"))
        return dict(
            approved=True,
            scope="preflight only",
            plan_sha256=plan["plan_sha256"],
            requires_dispatch_recheck=True,
        )


def run_file(key, folder="task_runs"):
    return ops.plan_path(key, folder)


class Run:
    mono = staticmethod(time.monotonic)
    unix = staticmethod(time.time)
    skill_status = staticmethod(status)

    def __init__(self, plan, token, dry):
        self.plan, self.token, self.dry = plan, token, dry
        self.key = secrets.token_hex(16)
        self.path = run_file(self.key)
        self.cancel_path = run_file(self.key, "task_cancels")
        self.tree = bt.TaskTreeExecutor(self, plan["tree"], dry_run=dry)
        self.controller = None
        self.travel = 0.0
        self.previous = None
        self.arrival = None
        self.velocity = 0.0
        self.turn = None
        self.moving = False
        self.physical = any(l["skill"] in NAV for l in leaves(plan["tree"]))
        self.ready = threading.Event()
        self.error = None
        self.detail = {}
        self.start = time.time()

    def record(self):
        data = dict(
            **self.tree.status(),
            run_id=self.key,
            task_plan_id=self.plan["plan_id"],
            started_at=self.start,
            updated_at=time.time(),
            distance_m=self.travel,
            last_result=self.detail,
            navigation=self.controller.status() if self.controller else None
        )
        ops.write(self.path, data)
        return data

    def check(self):
        require(not self.cancel_path.exists(), "cancelled")
        require(self.mono() < self.deadline, "run deadline exceeded")
        if self.physical and not self.dry:
            guard(self.plan, self.token)
        elif not self.dry:
            ops.authorize(self.token)

    def sense(self):
        self.check()
        data, pose, cfg = adv.navigation_context()
        require(ops.digest(cfg) == self.plan["navigation"], "navigation configuration changed")
        self.safe = checked_grid(self.env, data, pose, cfg, time.time())
        self.data, self.pose = data, pose
        xy = (pose["x_m"], pose["y_m"])
        if self.previous is not None:
            self.travel += math.dist(self.previous, xy)
        self.previous = xy
        require(self.travel < self.env["max_distance_m"], "distance budget reached")
        require(self.slip.update(self.mono(), self.velocity, xy) != TRIP, "slip or stall")

    def local_map(self):
        return self.data

    def localization(self):
        return self.pose

    def motion_blocked(self):
        return self.cancel_path.exists()

    def obstacle_tripped(self):
        return bridge("check_clearance").get("state") != "clear"

    def plan_route(self, start, goal, data):
        path = nav.astar(self.safe, nav.cell(data, start), nav.cell(data, goal))
        points = [nav.world(data, c) for c in path] + [goal]
        require(
            inside_route(
                self.safe, data, [start] + points, self.env["max_distance_m"] - self.travel
            ),
            "route exceeds envelope",
        )
        return points

    def route_valid(self, loc, route, data):
        return inside_route(
            self.safe,
            data,
            [(loc["x_m"], loc["y_m"])] + route,
            self.env["max_distance_m"] - self.travel,
        )

    def ticket(self, code):
        token = secrets.token_hex(16)
        ops.write(
            ops.ROOT / "motion_ticket.json",
            dict(
                ticket=token,
                code=code,
                epoch=self.plan["epoch"],
                issued=self.mono(),
                run_id=self.key,
            ),
        )
        require(
            bridge("phase4_step", ticket=token).get("msg") == "ack", "missing motion acknowledgment"
        )

    def drive(self, v, w):
        self.check()
        require(
            0 <= time.time() - self.pose["timestamp"] <= self.env["max_pose_age_s"]
            and 0 <= time.time() - self.data["timestamp"] <= 5,
            "inputs expired while planning",
        )
        # The Mega supports discrete forward/turn codes. Never infer that a
        # requested continuous velocity is a measured speed.
        code = ("L" if w > 0 else "R") if v == 0 else "F"
        self.velocity = self.env["drive_speed_mps"] if code == "F" else 0.0
        if code == "F":
            self.turn = None
        elif self.turn is None or self.turn[0] != code:
            self.turn = code, self.mono(), self.pose["yaw_deg"]
        elif self.mono() - self.turn[1] >= 1.5:
            change = math.remainder(self.pose["yaw_deg"] - self.turn[2], 360)
            signed = math.radians(change) * (1 if code == "L" else -1)
            require(
                signed >= 0.25 * self.env["turn_rate_radps"] * 1.5,
                "turn stalled or wrong direction",
            )
            self.turn = None
        self.moving = True
        self.ticket(code)

    def stop(self):
        if self.moving:
            self.ticket("S")
            self.moving = False
        self.velocity = 0.0
        self.turn = None

    def interrupt_leaf(self):
        if self.physical and not self.dry:
            require(bridge("stop").get("msg") == "ack", "stop unconfirmed")
            self.moving = False

    def eval_condition(self, name):
        if self.dry:
            return True
        try:
            if name == "battery_ok":
                battery({"min_soc_percent": 20})
            elif name == "arm_ready":
                return ARM_STATE.get() == "READY"
            elif name == "localization_fresh":
                localize()
            elif name == "map_fresh":
                adv.map_data()
            else:
                return not self.obstacle_tripped()
            return True
        except Exception:
            return False

    def execute_skill(self, skill, p, dry):
        if dry:
            self.detail = {"simulated": skill, "physical_action": False}
            return bt.SUCCESS
        self.check()
        if skill in READ:
            try:
                if skill == "inspect_robot":
                    result = unpack(core.robot_get_state({}))
                    ok = not result["platform"].get("error")
                else:
                    result = unpack(adv.robot_find_object(p))
                    ok = bool(result.get("last_known"))
                self.detail = result
                return bt.SUCCESS if ok else bt.FAILURE
            except Exception as exc:
                self.detail = {"error": str(exc)}
                return bt.FAILURE
        require(skill in NAV, "unsupported live skill")
        if not self.controller:
            self.slip = SlipStallDetector(min_expect_m=0.01)
            self.sense()
            if skill == "navigate_to_location":
                x, y = self.plan["places"][p["name"]]
                p = {
                    "goal": dict(x_m=x, y_m=y, yaw_deg=self.pose["yaw_deg"]),
                    "max_speed_mps": self.env["max_speed_mps"],
                }
            goal, v, t = check_goal(p)
            self.arrival_tolerance = t
            self.controller = GotoController(
                self,
                max_duration_s=self.env["max_duration_s"],
                waypoint_tol_m=min(0.08, 0.4 * self.data["resolution_m"]),
                turn_threshold_rad=0.12,
                turn_rate_radps=self.env["turn_rate_radps"],
            )
            self.controller.start(goal, t, v)
        else:
            self.sense()
        state = self.controller.tick()
        if state == bt.RUNNING:
            return bt.RUNNING
        self.detail = self.controller.status()
        # No physical failure (including a stop) may enter retry or fallback.
        require(state == ARRIVED, "navigation aborted: " + str(self.controller.reason))
        if self.arrival is None:
            # Recheck with an observation acquired after issuing stop.
            self.arrival = time.time()
            return bt.RUNNING
        if self.pose["timestamp"] <= self.arrival:
            require(
                time.time() - self.arrival <= self.env["max_pose_age_s"],
                "no fresh arrival verification",
            )
            return bt.RUNNING
        g = self.controller.goal
        require(
            math.hypot(g["x_m"] - self.pose["x_m"], g["y_m"] - self.pose["y_m"])
            <= self.arrival_tolerance
            and abs(math.remainder(g["yaw_deg"] - self.pose["yaw_deg"], 360))
            <= self.controller.yaw_tol_deg,
            "post-stop pose outside tolerance",
        )
        self.arrival = None
        self.controller = None
        return bt.SUCCESS

    def run(self):
        require(self.tree.state == bt.READY, "run refused: " + str(self.tree.blocked))
        if not self.dry and self.physical:
            self.env = approval(self.plan, self.token)
            ops.plan_path(self.plan["plan_id"], "task_grants").unlink()
        if not self.dry:
            # Keep the exact reviewed tree for diagnostics without restoring authority.
            ops.write(run_file(self.key, "task_history"), self.plan)
            ops.plan_path(self.plan["plan_id"], "plans").unlink()
        self.deadline = self.mono() + (
            self.env["max_duration_s"] if self.physical and not self.dry else 60
        )
        self.tree.start()
        self.record()
        self.ready.set()
        try:
            while self.tree.state == bt.RUNNING:
                self.check()
                self.tree.tick()
                if self.tree.state == bt.RUNNING:
                    if not self.dry:
                        self.record()
                    if not self.dry:
                        time.sleep(0.075)
        except Exception as exc:
            self.tree.state = bt.CANCELLED if self.cancel_path.exists() else bt.STOPPED
            self.tree.reason = str(exc)
        finally:
            if self.moving:
                try:
                    self.interrupt_leaf()
                except Exception as exc:
                    self.tree.state = bt.STOPPED
                    self.tree.reason += "; stop unconfirmed: " + str(exc)
        return self.record()

    def worker(self):
        try:
            with ops.action_lock(), core._arm_transaction_lock:
                require(self.plan == task_plan(self.plan["plan_id"]), "plan changed")
                ops.authorize(self.token)
                active = ops.ROOT / "active_task_run.json"
                old = ops.read(active)
                if old:
                    mark_interrupted(old["run_id"])
                ops.write(active, {"run_id": self.key, "physical": self.physical})
                try:
                    self.run()
                finally:
                    active.unlink(missing_ok=True)
        except Exception as exc:
            self.error = str(exc)
        finally:
            self.ready.set()


def mark_interrupted(key):
    path = run_file(key)
    record = ops.read(path)
    if record and record["state"] == bt.RUNNING:
        record.update(state=bt.STOPPED, reason="executor exited; no resume")
        ops.write(path, record)


def execute(pid, args):
    plan = task_plan(pid)
    dry = args.get("dry_run", True)
    require(type(dry) is bool, "dry_run must be boolean")
    job = Run(plan, args.get("control_token"), dry)
    if dry:
        return job.run()
    require(args.get("operator_confirmed") is True, "operator confirmation required")
    threading.Thread(target=job.worker, daemon=True).start()
    job.ready.wait()
    require(job.error is None, job.error)
    return {"run_id": job.key, "state": "accepted", "dry_run": False}


@handler
def robot_execute_task(args):
    return execute(args["task_plan_id"], args)


@handler
def platform_goto_pose(args):
    if args.get("execute") is True:
        require(
            set(args) <= {"plan_id", "execute", "operator_confirmed", "control_token"},
            "execute by plan ID only",
        )
        pid = args["plan_id"]
        require(task_plan(pid)["tree"].get("skill") == "goto_pose", "expected a goto plan")
        return execute(pid, {**args, "dry_run": False})
    params = {k: v for k, v in args.items() if k in ("goal", "tolerance_m", "max_speed_mps")}
    return propose("Go to pose", dict(node="skill", skill="goto_pose", parameters=params))


@handler
def robot_get_task_progress(args):
    if "run_id" not in args:
        paths = sorted(
            (ops.ROOT / "task_runs").glob("*.json"), key=lambda p: p.stat().st_mtime, reverse=True
        )
        return {"recent_runs": [p.stem for p in paths[:10]]}
    key = args["run_id"]
    path = run_file(key)
    doc = ops.read(path)
    require(doc, "unknown run")
    if doc["state"] == bt.RUNNING and not doc["dry_run"]:
        try:
            with ops.action_lock():
                mark_interrupted(key)
        except ops.Busy:
            pass
    return ops.read(path)


@handler
def robot_cancel_task(args):
    key = args["run_id"]
    doc = ops.read(run_file(key))
    require(doc, "unknown run")
    if doc["state"] != bt.RUNNING:
        return doc
    ops.write(run_file(key, "task_cancels"), {"cancelled": True})
    active = ops.read(ops.ROOT / "active_task_run.json") or {}
    if active.get("run_id") == key and active.get("physical"):
        require(bridge("stop").get("msg") == "ack", "stop unconfirmed")
    return {"run_id": key, "cancel_requested": True}
