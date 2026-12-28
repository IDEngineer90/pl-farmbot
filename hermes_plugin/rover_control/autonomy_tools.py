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
import exploration
import navigation_mission as mission
from robot_training import recorder
from mapping import clearance, frontiers
from . import survey_schemas
import robot_navigation as nav
import robot_trajectory as traj
from autonomy_envelope import arm_parked, check_config, checked_grid, check_goal, inside_route, require
from goto_controller import GotoController, ARRIVED
import task_tree as bt
from slip_stall import SlipStallDetector, TRIP

NAV = {"goto_pose", "navigate_to_location", "autonomous_navigation"}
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
        and 0 <= time.time() - loc["timestamp"] <= (0.5 if loc.get("native_session") else 2),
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
        "registered": skill in adv.SKILLS or skill in NAV,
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
        if skill == "autonomous_navigation":
            require(leaf is tree and p == {}, "navigation mission must be a standalone task")
        elif skill == "goto_pose":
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


def propose(goal, tree, exploration_id=None):
    require(isinstance(goal, str) and 1 <= len(goal) <= 500, "task goal required")
    count = validate(tree)
    require(tree.get("skill") != "autonomous_navigation", "use robot_plan_continuous_exploration")
    gaps, previews, places = [], [], {}
    native_session = None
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
                native_session = pose.get("native_session")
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
            native_session=native_session,
            survey=(
                exploration.binding(ops, exploration_id, tree)
                if exploration_id is not None
                else None
            ),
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
    return propose(args["goal"], args["tree"], args.get("exploration_id"))


def task_plan(pid):
    plan = ops.load_plan(pid)
    require(plan["kind"] == "phase4_task", "wrong plan kind")
    validate(plan["tree"])
    require(
        (plan["tree"].get("skill") == "autonomous_navigation") == bool(plan.get("mission")),
        "missing or inconsistent navigation mission",
    )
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
    if cfg.get("adapter") == "native" or plan.get("native_session") or st.get("native_rgbd"):
        require(
            cfg.get("adapter") == "native"
            and st.get("native_rgbd") is True
            and plan.get("native_session"),
            "native mapping session required",
        )
        clearance.guard_config(cfg, env, read_project("navigation_config"))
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
    if plan.get("mission"):
        require(
            env.get("allow_continuous_navigation") is True
            and cfg["source"] == "rtabmap"
            and plan.get("native_session")
            and not (ops.ROOT / "arm_scan_hold.json").exists(),
            "continuous native navigation disabled or scan hold active",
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
    if plan.get("mission"):
        require(grant.get("continuous_navigation") is True, "dedicated survey grant required")
        mission.tracking(data, pose, time.time())
        policy = plan["mission"]
        require(
            policy["camera_session"] == pose["camera_session"]
            and policy["mapping_mode"] == pose["mode"]
            and math.dist(exploration.xyz(pose), exploration.xyz(policy["origin"])) <= 0.1,
            "mission start changed",
        )
        here = exploration.xyz(pose)
        first = exploration.xyz(plan["first_view"]["goal"])
        _, outward = mission.route(data, safe, here, first)
        require(outward <= policy["range_m"] + 1e-7, "first viewpoint beyond leg limit")
        mission.budget(
            ops,
            adv.PROJECT,
            policy,
            0,
            outward + exploration.distance(data, safe, first, exploration.xyz(policy["origin"])),
        )
    require(pose.get("native_session") == plan.get("native_session"), "mapping session changed")
    require(bridge("get_status").get("last_cmd") == "S", "issue platform_stop before preview")
    snapshot = core._checked_snapshot()
    require(arm_parked(snapshot, env), "arm/carriage outside commissioned park")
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
        if l["skill"] == "autonomous_navigation":
            xy = exploration.xyz(plan["first_view"]["goal"])
        elif l["skill"] == "navigate_to_location":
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
def robot_navigation_readiness(args):
    require(not args, "no arguments expected")
    issues = []
    env = read_project("autonomy_envelope")
    report = dict(execution_allowed=False, blockers=issues, lease=ops.public_lease(), sweep={})
    if not report["lease"]["active"]:
        issues.append("no active control lease")
    if env.get("allow_continuous_navigation") is not True:
        issues.append("continuous navigation disabled")
    if (ops.ROOT / "arm_scan_hold.json").exists():
        issues.append("arm scan hold active")
    try:
        st = bridge("get_status")
        report["platform"] = {
            k: st.get(k)
            for k in (
                "mode",
                "last_cmd",
                "native_rgbd",
                "phase4_live",
                "maintenance_mode",
                "obstacle_tripped",
            )
        }
        if (
            st.get("mode") != "MANUAL"
            or st.get("last_cmd") != "S"
            or st.get("maintenance_mode") is not False
            or st.get("obstacle_tripped") is not False
        ):
            issues.append("platform not in stopped, unobstructed MANUAL state")
        if st.get("phase4_live") is not True or st.get("native_rgbd") is not True:
            issues.append("native RGB-D or live Phase 4 disabled on PL")
    except Exception as exc:
        issues.append("platform unavailable: " + str(exc))
    try:
        check_config(env, time.time())
        loc = read_project("localization_config")
        require(
            loc.get("verified") is True
            and loc.get("adapter") == "native"
            and loc.get("source") == env["source"] == "rtabmap"
            and loc.get("map_id") == env["map_id"],
            "verified native localization required",
        )
        clearance.guard_config(loc, env, read_project("navigation_config"))
    except Exception as exc:
        issues.append("configuration: " + str(exc))
    # Expose raw per-direction observations for commissioning even while
    # the map is unverified. These are never used to grant motor authority.
    report["mapping"] = unpack(robot_mapping_status({}))
    try:
        data, pose, cfg = adv.navigation_context()
        mission.tracking(data, pose, time.time())
        report["position"] = dict(
            mission.start_pose(pose),
            map_id=data["map_id"],
            position_error_m=pose["position_error_m"],
        )
        sweep = ops.read(ops.ROOT / "depth_sweep.json", {})
        for code in "FLR":
            try:
                clearance.require_sweep(sweep, pose, code, time.time())
                report["sweep"][code] = "clear"
            except ValueError:
                report["sweep"][code] = "blocked, unseen or stale"
        if "clear" not in report["sweep"].values():
            issues.append("no direction has fresh verified sweep coverage")
        if report["sweep"]["L"] != "clear" or report["sweep"]["R"] != "clear":
            report["turn_warning"] = "Unobserved or blocked turns will stop this mission."
        checked_grid(env, data, pose, cfg, time.time())
    except Exception as exc:
        issues.append("map or pose: " + str(exc))
    energy = exploration.estimate(ops, adv.PROJECT, 0, env.get("min_soc_percent", 20))
    if not energy.get("above_reserve"):
        issues.append(energy.get("reason", "battery below reserve"))
    report["energy"] = energy
    report["arm_state"] = ARM_STATE.get()
    if report["arm_state"] != "READY":
        issues.append("arm not ready")
    report["note"] = (
        "Diagnostic only. Physical park, actual route, clearance per direction and grant rechecked on dispatch."
    )
    return report


@handler
def robot_plan_continuous_exploration(args):
    from .schemas import TOOL_SCHEMAS

    survey_schemas.validate(args, TOOL_SCHEMAS["robot_plan_continuous_exploration"]["parameters"])
    env = read_project("autonomy_envelope")
    data, pose, cfg = adv.navigation_context()
    mission.tracking(data, pose, time.time())
    safe = checked_grid(env, data, pose, cfg, time.time())
    policy = mission.policy(args, pose, env, ops.digest(read_project("exploration_energy")))
    first = mission.select(policy, data, pose, cfg, safe, [exploration.xyz(pose)], 0.0, env)
    require(first is not None, "no reachable unvisited viewpoint within range and return budget")
    energy = mission.budget(ops, adv.PROJECT, policy, 0, first["path_m"] + first["return_m"])
    st = bridge("get_status")
    require(
        st.get("last_cmd") == "S" and st.get("native_rgbd") is True, "stopped native PL required"
    )
    tree = dict(node="skill", skill="autonomous_navigation", parameters={})
    sig = signature()
    require(
        ops.digest(cfg) == sig["navigation"] and ops.digest(env) == sig["envelope"],
        "configuration changed during preview",
    )
    nav.checked_pose(pose, data, cfg)
    plan = ops.make_plan(
        dict(
            kind="phase4_task",
            goal="Bounded autonomous indoor navigation",
            tree=tree,
            mission=policy,
            first_view=first,
            lease=ops.public_lease(),
            epoch=st["motion_epoch"],
            arm_epoch=core._arm_stop_generation,
            places={},
            preview_maps=[data["map_id"]],
            native_session=pose["native_session"],
            survey=None,
            **sig
        )
    )
    return dict(
        task_plan_id=plan["plan_id"],
        plan_sha256=plan["plan_sha256"],
        policy=policy,
        first_view=first,
        energy=energy,
        execution_allowed=False,
        review="One bounded run with dynamic viewpoint selection. Requires dedicated local survey approval.",
    )


@handler
def robot_auto_approve(args):
    # Diagnostic preflight. New observations must be checked again on dispatch.
    with ops.action_lock(), core._arm_transaction_lock:
        plan = task_plan(args["plan_id"])
        exploration.check_leg(ops, plan)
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
        self.mission = mission.Mission(plan) if plan.get("mission") else None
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
        if self.mission:
            data["mission"] = self.mission.status()
        ops.write(self.path, data)
        return data

    def check(self):
        require(not self.cancel_path.exists(), "cancelled")
        require(self.mono() < self.deadline, "run deadline exceeded")
        if self.physical and not self.dry:
            guard(self.plan, self.token)
            exploration.check_leg(ops, self.plan, self.key)
        elif not self.dry:
            ops.authorize(self.token)

    def sense(self):
        self.check()
        data, pose, cfg = adv.navigation_context()
        require(ops.digest(cfg) == self.plan["navigation"], "navigation configuration changed")
        self.safe = checked_grid(self.env, data, pose, cfg, time.time())
        self.data, self.pose = data, pose
        require(
            pose.get("native_session") == self.plan.get("native_session"), "mapping session changed"
        )
        xy = (pose["x_m"], pose["y_m"])
        if self.plan.get("native_session"):
            odom = pose["odom_xy_m"]
            require(len(odom) == 2 and all(map(nav.number, odom)), "invalid continuous odometry")
            xy = tuple(odom)
        if self.previous is not None:
            self.travel += math.dist(self.previous, xy)
        self.previous = xy
        if self.mission:
            self.cfg = cfg
            self.mission.observe(self, ops, adv.PROJECT)
        exploration.check_budget(ops, adv.PROJECT, self)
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
        if self.mission:
            path, _ = mission.route(data, self.safe, list(start), list(goal))
            points = path[1:]
        else:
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
        if self.plan.get("native_session") and code != "S":
            arm = core._checked_snapshot()
            for field, parked in (("joints", "park_joints"), ("ext_axes", "park_ext_axes")):
                require(
                    len(arm[field]) == len(self.env[parked])
                    and all(abs(v - w) <= 0.1 for v, w in zip(arm[field], self.env[parked])),
                    "camera mount outside commissioned park",
                )
            require(
                self.unix() - self.pose["timestamp"] <= self.env["max_pose_age_s"],
                "pose expired during park check",
            )
            clearance.require_sweep(
                ops.read(ops.ROOT / "depth_sweep.json", {}), self.pose, code, time.time()
            )
        if self.mission and code != "S":
            self.mission.issued_at = self.unix()
            require(
                self.mono() < self.deadline and not self.cancel_path.exists(),
                "mission expired or cancelled before dispatch",
            )
        token = secrets.token_hex(16)
        ops.write(
            ops.ROOT / "motion_ticket.json",
            dict(
                ticket=token,
                native_session=self.plan.get("native_session"),
                code=code,
                epoch=self.plan["epoch"],
                issued=self.mono(),
                run_id=self.key,
            ),
        )
        require(
            bridge("phase4_step", ticket=token).get("msg") == "ack", "missing motion acknowledgment"
        )

        if recorder.ACTIVE is not None:
            recorder.emit("drive", code=code, run_id=self.key, pose=self.pose, acknowledged=True)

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
        if self.mission and not self.mission.fresh_command(self.pose):
            return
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
            if self.mission:
                p = dict(
                    goal=self.mission.target["goal"],
                    max_speed_mps=self.env["drive_speed_mps"],
                    tolerance_m=0.08,
                )
            elif skill == "navigate_to_location":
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
        if self.mission:
            require(bridge("get_status").get("last_cmd") == "S", "stop not acknowledged")
            if not self.mission.arrived(self, ops, adv.PROJECT):
                return bt.RUNNING
        self.arrival = None
        self.controller = None
        if self.mission and self.mission.target is not None:
            return bt.RUNNING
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
        result = self.record()
        recorder.emit("task", run_id=self.key, dry_run=self.dry, state=result["state"],
                      reason=result.get("reason"), distance_m=self.travel)
        return result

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
                    with exploration.leg(ops, self, adv.PROJECT):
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


@handler
def robot_mapping_status(args):
    from mapping import live

    info = ops.read(ops.ROOT / "mapping_status.json", {})
    info["default_mode"] = live.DEFAULT_MODE
    info["mapping_active"] = False
    now = time.time()
    stamp = info.get("timestamp")
    info["execution_allowed"] = False
    if info.get("closed") is True or not info.get("native_session"):
        info.update(tracking=False, verified=False, localization_valid=False)
        cfg = read_project("localization_config")
        name = cfg.get("map_id")
        info["configured_map"] = name
        try:
            db = live.sessions.database(ops.ROOT / "rtabmap", name)
            if not db.exists() and not db.is_symlink():
                live.sessions.closed(db, fresh=True)
                info.update(
                    map_state="missing",
                    next_action="Check the map ID and backups. Use robot_mapping_create only for a first survey.",
                )
            else:
                live.check_request(cfg, db, live.DEFAULT_MODE, False)
                info.update(
                    map_state="available",
                    next_action="Use robot_mapping_start to localize after confirming park.",
                )
        except Exception as exc:
            info.update(
                map_state="unavailable",
                next_action="Inspect configuration or database before starting: " + str(exc),
            )
        try:
            test_db = live.commissioning_database(ops.ROOT, name)
            if test_db.exists() or test_db.is_symlink():
                with live.sessions.reader(test_db):
                    pass
                info.update(commissioning_map_state="recorded", commissioning_database=str(test_db))
            else:
                info["commissioning_map_state"] = "missing"
        except Exception:
            info["commissioning_map_state"] = "unavailable"
        if info.get("commissioning_map_state") == "recorded" and info.get("map_state") == "missing":
            info["next_action"] = "Inspect the camera-only commissioning database; measure and review calibration before creating an operational map."
        return info
    if not nav.number(stamp) or not 0 <= now - stamp <= 0.5:
        return dict(
            default_mode=live.DEFAULT_MODE,
            mode=info.get("mode"),
            mapping_active=None,
            next_action=(
                "Check commissioning session closure and camera. Do not use this recording for navigation."
                if info.get("mode") == live.COMMISSIONING_MODE
                else "Check the current session and camera. After closure, retry localization. Never switch to mapping on tracking loss."
            ),
            tracking=False,
            native_session=info.get("native_session"),
            verified=False,
            localization_valid=False,
            execution_allowed=False,
            reason=info.get("reason", "missing or stale mapping status"),
        )
    info["mapping_active"] = info.get("mode") in live.RECORD_MODES and info.get("tracking") is True
    if info.get("mode") == live.COMMISSIONING_MODE:
        info.update(verified=False, tracking_ok=False, localization_valid=False,
                    commissioning=True, execution_allowed=False)
        info["age_s"] = now - stamp
        return info
    info.setdefault("tracking", False)
    info.setdefault("localization_valid", False)
    info["age_s"] = now - stamp
    sweep = ops.read(ops.ROOT / "depth_sweep.json", {})
    if (
        sweep.get("native_session") == info.get("native_session")
        and sweep.get("camera_session") == info.get("camera_session")
        and nav.number(sweep.get("timestamp"))
        and 0 <= now - sweep["timestamp"] <= 0.25
    ):
        info["sweep"] = sweep.get("states")
    return info


def survey_handler(name):
    @handler
    def invoke(args):
        survey_schemas.validate(args, survey_schemas.TOOLS[name]["parameters"])

        def access(cmd):
            if cmd == "check_clearance":
                return core._bridge_call({"cmd": cmd})
            require(cmd == "stop", "unsupported survey command")
            return bridge("stop")

        return exploration.call(name, args, ops, adv.PROJECT, frontiers.rank, access)

    return invoke


for _tool in survey_schemas.TOOLS:
    globals()[_tool] = survey_handler(_tool)


def _mapping_process(args, mode="localize"):
    import os
    import subprocess
    import sys
    from mapping import live

    commissioning = mode == live.COMMISSIONING_MODE
    writing = mode in live.RECORD_MODES
    allowed = {"name", "park_confirmed", "control_token"}
    if writing:
        allowed.add("mapping_confirmed")
        require(
            "name" in args and args.get("mapping_confirmed") is True,
            "map name and explicit mapping_confirmed=true required",
        )
    if commissioning:
        allowed.add("drives_isolated")
        require(args.get("drives_isolated") is True, "confirm all actuators physically isolated and arm secured")
    require(set(args) <= allowed, "unexpected mapping arguments")
    cfg = read_project("localization_config")
    live.validate(cfg, mode)
    name = ops.name(args.get("name", cfg["map_id"]))
    require(
        name == cfg["map_id"] and args.get("park_confirmed") is True,
        "confirm parked camera and use the configured map ID",
    )
    status = bridge("get_status")
    require(
        status.get("native_rgbd") is True
        and status.get("last_cmd") == "S"
        and status.get("mode") == "MANUAL"
        and status.get("maintenance_mode") is False,
        "stationary PL in native RGB-D mode required",
    )
    if commissioning:
        live.commissioning_epoch(status, cfg)
    require(not (live.runtime_dir() / "capture.enabled").exists(), "capture already enabled")
    require(not (ops.ROOT / "arm_scan_hold.json").exists(), "arm scan hold active")
    folder = ops.ROOT.resolve() / "rtabmap"
    db = live.commissioning_database(ops.ROOT.resolve(), name) if commissioning else live.sessions.database(folder, name)
    with live.sessions.exclusive(ops.ROOT):
        live.check_request(cfg, db, mode, args.get("mapping_confirmed", False),
                           drives_isolated=args.get("drives_isolated", False))
        folder.mkdir(exist_ok=True, mode=0o700)
    project = adv.PROJECT.resolve()
    require((project / "build/mapping/pl_rgbd_worker").is_file(), "build pl_rgbd_worker first")
    env = dict(
        os.environ, ROVER_PROJECT_DIR=str(project), ROVER_RUNTIME_DIR=str(ops.ROOT.resolve())
    )
    session_id = secrets.token_hex(16)
    with (folder / "native.log").open("ab") as log:
        proc = subprocess.Popen(
            [
                sys.executable,
                "-m",
                "mapping.live",
                mode,
                str(db),
                "--park-confirmed",
                *(["--confirm-mapping"] if writing else []),
                *(["--drives-isolated"] if commissioning else []),
                "--native-session",
                session_id,
            ],
            cwd=project,
            env=env,
            stdin=subprocess.DEVNULL,
            stdout=log,
            stderr=log,
            start_new_session=True,
        )
    threading.Thread(target=proc.wait, daemon=True).start()
    return dict(
        requested=mode,
        default_mode=live.DEFAULT_MODE,
        mapping_requested=writing,
        commissioning=commissioning,
        native_session=session_id,
        name=name,
        tracking_confirmed=False,
        execution_allowed=False,
        next_tool="robot_mapping_status",
    )


@core._control_action
@handler
def robot_mapping_start(args):
    return _mapping_process(args)


@core._control_action
@handler
def robot_mapping_create(args):
    from mapping import live

    args = dict(args)
    commissioning = args.pop("commissioning", False)
    require(type(commissioning) is bool, "commissioning must be a boolean")
    return _mapping_process(args, live.COMMISSIONING_MODE if commissioning else "new")


robot_mapping_load = robot_mapping_start
robot_relocalize = robot_mapping_start


@core._control_action
@handler
def robot_mapping_extend(args):
    return _mapping_process(args, "extend")


@core._control_action
@handler
def robot_mapping_stop(args):
    from mapping.frame_feed import runtime_dir

    key = args["native_session"]
    ops.plan_path(key, "checks")  # validate the session ID before composing a path
    require(
        ops.read(ops.ROOT / "mapping_status.json", {}).get("native_session") == key
        and (runtime_dir() / "capture.enabled").read_text().strip() == key,
        "inactive mapping session",
    )
    (runtime_dir() / ("stop." + key)).touch()
    return dict(stop_requested=True, native_session=key, closed=False)


@core._control_action
@handler
def robot_mapping_save(args):
    from mapping import sessions

    with sessions.exclusive(ops.ROOT):
        sessions.copy_db(_map_file(args["name"]), _map_file(args["archive"]))
    return dict(archive=args["archive"], saved=True)


robot_mapping_backup = robot_mapping_save


def _map_file(name):
    from mapping import sessions

    return sessions.database(ops.ROOT / "rtabmap", name)


@core._control_action
@handler
def robot_mapping_restore(args):
    from mapping import sessions

    with sessions.exclusive(ops.ROOT):
        sessions.copy_db(_map_file(args["archive"]), _map_file(args["name"]))
    return dict(name=args["name"], restored=True, verified=False)


@core._control_action
@handler
def robot_mapping_merge(args):
    from mapping import sessions

    with sessions.exclusive(ops.ROOT):
        return sessions.merge(
            _map_file(args["name"]), _map_file(args["incoming"]), _map_file(args["output"])
        )


@handler
def robot_mapping_sessions(args):
    from mapping import sessions

    with sessions.exclusive(ops.ROOT):
        return sessions.overview(_map_file(args["name"]))


@handler
def robot_mapping_changes(args):
    from mapping import sessions

    with sessions.exclusive(ops.ROOT):
        return sessions.changes(
            _map_file(args["name"]),
            adv.PROJECT / "build/mapping/pl_rgbd_worker",
            args.get("session_id"),
        )
