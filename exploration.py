"""Pi survey state and Phase 4 binding. No camera/serial ownership or grants."""

import contextlib
import math
import secrets
import time

from autonomy_envelope import require, checked_grid
import robot_navigation as nav
from mapping.frontiers import rank as rank_local


def session_path(ops, key):
    return ops.plan_path(key, "explorations")


@contextlib.contextmanager
def locked(ops):
    import fcntl

    ops.ROOT.mkdir(parents=True, exist_ok=True)
    with (ops.ROOT / "survey.lock").open("a") as stream:
        fcntl.flock(stream, fcntl.LOCK_EX)
        yield


def snapshot(ops, project, session=None):
    data = ops.read(ops.ROOT / "local_map.json")
    grid = nav.checked_map(data)
    cfg = ops.read(project / "navigation_config.json")
    pose = ops.read(ops.ROOT / "localization.json")
    radius = nav.checked_pose(pose, data, cfg)
    if session:
        require(
            session["map_id"] == data["map_id"]
            and session.get("native_session") == pose.get("native_session"),
            "map changed, survey invalid",
        )
    if pose.get("source") == "rtabmap":
        require(data["timestamp"] == pose["timestamp"], "waiting for matching map and pose")
    envelope = ops.read(project / "autonomy_envelope.json", {})
    if envelope.get("verified") is True and envelope.get("allow_live_dispatch") is True:
        safe = checked_grid(envelope, data, pose, cfg, time.time())
        radius += envelope["stopping_margin_m"]
    else:
        safe = nav.safe_cells(grid, data["resolution_m"], radius)
    start = nav.cell(data, [pose["x_m"], pose["y_m"]])
    require(nav.free(safe, start), "current footprint is outside known free space")
    return data, grid, cfg, pose, safe, start, radius


def estimate(ops, project, distance, reserve):
    cfg = ops.read(project / "exploration_energy.json", {})
    battery = ops.read(project / "battery_state.json", {})
    result = dict(distance_m=distance, available=False, reserve_percent=reserve)
    if not (
        cfg.get("verified") is True
        and all(
            nav.number(cfg.get(k)) and cfg[k] > 0
            for k in ("capacity_wh", "wh_per_m", "overhead_wh", "safety_factor")
        )
        and cfg["safety_factor"] >= 1
    ):
        return dict(result, reason="measured exploration_energy.json required")
    wh = (distance * cfg["wh_per_m"] + cfg["overhead_wh"]) * cfg["safety_factor"]
    result.update(estimated_wh=wh)
    soc = battery.get("soc_percent")
    if not (
        nav.number(soc)
        and 0 <= soc <= 100
        and nav.number(battery.get("last_reading_ts"))
        and 0 <= time.time() - battery["last_reading_ts"] <= 30
    ):
        return dict(result, reason="missing or stale battery")
    after = soc - 100 * wh / cfg["capacity_wh"]
    return dict(
        result,
        available=True,
        soc_percent=soc,
        remaining_percent=after,
        above_reserve=after > reserve,
    )


def coverage(grid, res):
    known = int((grid != -1).sum())
    return dict(
        known_percent=round(100 * known / grid.size, 2),
        known_m2=round(known * res**2, 3),
        free_m2=round(int((grid == 0).sum()) * res**2, 3),
        window_m2=round(grid.size * res**2, 3),
        scope="current grid window only",
    )


def xyz(pose):
    return [pose["x_m"], pose["y_m"]]


def summary(s):
    return {k: v for k, v in s.items() if k not in ("history", "discoveries", "legs")} | dict(
        visits=len(s["history"]), observations=len(s["discoveries"]), completed_legs=len(s["legs"])
    )


def distance(data, safe, a, b):
    if a == b:
        return 0.0
    cells = nav.astar(safe, nav.cell(data, a), nav.cell(data, b))
    points = [a] + [nav.world(data, p) for p in cells] + [b]
    return sum(math.dist(x, y) for x, y in zip(points, points[1:]))


def discovery(s, args, pose):
    item = {
        k: args[k]
        for k in ("object", "location", "position_m", "gps", "quantity", "confidence")
        if k in args
    }
    if "position_m" in item:
        require(
            len(item["position_m"]) == 3 and all(map(nav.number, item["position_m"])), "invalid XYZ"
        )
    if "gps" in item:
        g = item["gps"]
        require(
            isinstance(g, dict)
            and set(g) == {"latitude", "longitude", "accuracy_m"}
            and all(map(nav.number, g.values()))
            and abs(g["latitude"]) <= 90
            and abs(g["longitude"]) <= 180
            and g["accuracy_m"] > 0,
            "invalid object GPS",
        )
    item.update(
        discovery_id=secrets.token_hex(16),
        observed_at=time.time(),
        map_id=s["map_id"],
        observer_pose={k: pose[k] for k in ("x_m", "y_m", "yaw_deg")},
        verified=False,
    )
    s["discoveries"].append(item)
    return item


def nearby(s, args):
    query = args["object"].strip().casefold()
    lat, lon, err = (args["near_gps"][k] for k in ("latitude", "longitude", "accuracy_m"))
    matches = []
    for item in s["discoveries"]:
        if (
            item["object"].strip().casefold() != query
            or "gps" not in item
            or item.get("quantity") == 0
        ):
            continue
        g = item["gps"]
        phi, other = map(math.radians, (lat, g["latitude"]))
        dlon = math.radians(lon - g["longitude"])
        a = (
            math.sin((phi - other) / 2) ** 2
            + math.cos(phi) * math.cos(other) * math.sin(dlon / 2) ** 2
        )
        meters = 12742000 * math.asin(math.sqrt(min(1, max(0, a))))
        matches.append(dict(item, distance_m=meters, uncertainty_m=err + g["accuracy_m"]))
    matches.sort(key=lambda row: row["distance_m"])
    ambiguous = any(
        row["distance_m"] - row["uncertainty_m"]
        <= matches[0]["distance_m"] + matches[0]["uncertainty_m"]
        for row in matches[1:]
    )
    return dict(
        matches=matches[:20],
        ambiguous=ambiguous,
        scope="survey GPS estimates only, verify availability and route",
    )


def new_session(args, data, pose):
    origin = {k: pose[k] for k in ("x_m", "y_m", "yaw_deg")}
    return dict(
        exploration_id=secrets.token_hex(16),
        map_id=data["map_id"],
        native_session=pose.get("native_session"),
        continuous=args.get("continuous", True),
        state="planning",
        home=origin,
        started=time.time(),
        deadline=time.time() + args.get("max_duration_minutes", 30) * 60,
        max_distance_m=args.get("max_distance_m", 50),
        minimum_battery_percent=args.get("minimum_battery_percent", 20),
        target_coverage_percent=args.get("target_coverage_percent", 95),
        range_m=args.get("range_m", 2),
        travel_m=0.0,
        history=[xyz(origin)],
        discoveries=[],
        legs=[],
        pending=None,
        run_id=None,
    )


def calculate(op, args, s, ops, project, rank, bridge):
    data, grid, cfg, pose, safe, start, radius = snapshot(ops, project, s)
    current, home = xyz(pose), xyz(s["home"])
    cov = coverage(grid, data["resolution_m"])
    if op == "get_map_coverage":
        return cov
    if op == "record_discovery":
        require(s["state"] == "planning" and not s["run_id"], "survey not stationary")
        return discovery(s, args, pose)
    if op == "scan_surroundings":
        clearance = bridge("check_clearance")
        require(clearance.get("fresh") is True, "no fresh depth available")
        return dict(pose=pose, coverage=cov, clearance=clearance, arm_moved=False)
    back = distance(data, safe, current, home)
    energy = estimate(ops, project, back, s["minimum_battery_percent"])
    if op == "estimate_return_energy":
        return energy
    require(s["state"] == "planning" and not s["run_id"], "survey inactive or already executing")
    if op == "resume_exploration":
        return summary(s)
    returning = (
        op == "return_home"
        or time.time() >= s["deadline"]
        or cov["known_percent"] >= s["target_coverage_percent"]
        or s["travel_m"] + back >= s["max_distance_m"]
    )
    candidates = []
    if not returning or op == "find_frontiers":
        packet = dict(
            safe=safe.tolist(),
            cells=data["cells"],
            resolution_m=data["resolution_m"],
            origin_m=data["origin_m"],
            start=start,
            home=nav.cell(data, home),
            radius=radius,
            range_m=s["range_m"],
            history=s["history"],
        )
        suggestions = rank(packet)
        require(isinstance(suggestions, list) and len(suggestions) <= 20, "invalid ranking")
        nav.checked_map(data)
        nav.checked_pose(pose, data, cfg)
        for point in suggestions:
            cell = point["cell"]
            require(
                len(cell) == 2
                and all(type(x) is int for x in cell)
                and nav.free(safe, cell)
                and nav.number(point["yaw_deg"])
                and abs(point["yaw_deg"]) <= 180,
                "invalid viewpoint",
            )
            xy = nav.world(data, cell)
            if any(math.dist(xy, p) < max(0.5, 2 * data["resolution_m"]) for p in s["history"]):
                continue
            outbound = distance(data, safe, current, xy)
            if outbound > s["range_m"] + 2 * data["resolution_m"]:
                continue
            total = outbound + distance(data, safe, xy, home)
            need = estimate(ops, project, total, s["minimum_battery_percent"])
            if s["travel_m"] + total > s["max_distance_m"] or (
                need["available"] and not need["above_reserve"]
            ):
                continue
            candidates.append(
                dict(
                    goal=dict(x_m=xy[0], y_m=xy[1], yaw_deg=point["yaw_deg"]),
                    path_m=outbound,
                    round_trip_m=total,
                    energy=need,
                )
            )
            if len(candidates) == 8:
                break
    if op == "find_frontiers":
        return dict(candidates=candidates, coverage=cov, return_energy=energy)
    returning = returning or not candidates
    if (
        returning
        and math.dist(current, home) <= 0.1
        and abs(math.remainder(pose["yaw_deg"] - s["home"]["yaw_deg"], 360)) <= 15
    ):
        s.update(pending=None, state="home")
        return dict(summary(s), reason="home pose within tolerance", coverage=cov)
    target = dict(goal=s["home"], path_m=back, energy=energy) if returning else candidates[0]
    tree = dict(node="skill", skill="goto_pose", parameters=dict(goal=target["goal"]))
    s["pending"] = dict(
        tree=tree,
        returning=returning,
        selection_id=secrets.token_hex(16),
        robot_plan_task=dict(
            goal="Return home" if returning else "Observe frontier",
            tree=tree,
            exploration_id=s["exploration_id"],
        ),
        energy=target["energy"],
    )
    return dict(
        target,
        returning=returning,
        coverage=cov,
        robot_plan_task=dict(
            goal="Return home" if returning else "Observe frontier",
            tree=tree,
            exploration_id=s["exploration_id"],
        ),
        requires_local_review=True,
    )


def advance(s, ops, project, rank):
    # Keep selecting new legs as observations arrive. The worker cannot grant
    # itself approval or replay a consumed task.
    try:
        result = calculate("select_exploration_target", {}, s, ops, project, rank, None)
        s["latest_coverage"] = result["coverage"]
    except Exception as exc:
        s.update(state="paused", pending=None, reason=str(exc))


def call(name, args, ops, project, rank, bridge):
    op = name.removeprefix("robot_")
    with locked(ops):
        if op == "start_exploration":
            data, grid, _, pose, *_ = snapshot(ops, project)
            s = new_session(args, data, pose)
            s["initial_coverage"] = coverage(grid, data["resolution_m"])
            if s["continuous"]:
                advance(s, ops, project, rank)
            ops.write(session_path(ops, s["exploration_id"]), s)
            return summary(s)
        key = args["exploration_id"]
        path = session_path(ops, key)
        s = ops.read(path)
        require(s and s["exploration_id"] == key, "unknown survey")
        if op == "get_exploration_status":
            return summary(s)
        if op == "get_exploration_report":
            if "near_gps" in args or "object" in args:
                require(
                    "near_gps" in args and "object" in args, "specify object and near_gps together"
                )
                return nearby(s, args)
            offset = args.get("offset", 0)
            return dict(
                summary(s), legs=s["legs"][-30:], discoveries=s["discoveries"][offset : offset + 30]
            )
        if op in ("pause_exploration", "cancel_exploration"):
            require(s["state"] not in ("home", "cancelled"), "survey ended")
            s.update(state="paused" if op == "pause_exploration" else "cancelled", pending=None)
            ops.write(path, s)
            if s["run_id"]:
                active = ops.read(ops.ROOT / "active_task_run.json", {})
                require(
                    active.get("run_id") == s["run_id"],
                    "executor changed, check physical stop locally",
                )
                ops.write(ops.plan_path(s["run_id"], "task_cancels"), {"cancelled": True})
                require(bridge("stop").get("msg") == "ack", "stop unconfirmed")
            return summary(s)
        if op == "resume_exploration":
            require(s["state"] == "paused" and not s["run_id"], "survey not paused or stop pending")
            s.update(state="planning", pending=None)
            s.pop("reason", None)
            if s["continuous"]:
                advance(s, ops, project, rank)
                ops.write(path, s)
                return summary(s)
        result = calculate(op, args, s, ops, project, rank, bridge)
        if "coverage" in result:
            s["latest_coverage"] = result["coverage"]
        ops.write(path, s)
        return result


def binding(ops, key, tree):
    s = ops.read(session_path(ops, key))
    require(
        s
        and s["state"] == "planning"
        and not s["run_id"]
        and s["pending"]
        and s["pending"]["tree"] == tree,
        "survey goal changed or inactive",
    )
    return dict(
        exploration_id=key,
        selection_id=s["pending"]["selection_id"],
        map_id=s["map_id"],
        native_session=s.get("native_session"),
    )


def check_leg(ops, plan, run_id=None):
    link = plan.get("survey")
    if not link:
        return
    s = ops.read(session_path(ops, link["exploration_id"]))
    require(
        s
        and s["state"] == "planning"
        and s["run_id"] == run_id
        and s["pending"]
        and s["pending"]["selection_id"] == link["selection_id"]
        and s["pending"]["tree"] == plan["tree"]
        and s.get("native_session") == link.get("native_session") == plan.get("native_session")
        and plan["preview_maps"] == [s["map_id"]],
        "survey paused, superseded or frame changed",
    )
    if not s["pending"]["returning"]:
        require(time.time() < s["deadline"], "survey time budget expired")
    return s


def check_budget(ops, project, job):
    s = check_leg(ops, job.plan, job.key)
    if not s:
        return
    data, safe = job.data, job.safe
    home = xyz(s["home"])
    current = xyz(job.pose)
    target = xyz(s["pending"]["tree"]["parameters"]["goal"])
    length = distance(data, safe, current, target)
    if not s["pending"]["returning"]:
        length += distance(data, safe, target, home)
    require(
        job.travel + s["travel_m"] + length <= s["max_distance_m"],
        "survey distance budget exceeded",
    )
    need = estimate(
        ops, project, length, max(job.env["min_soc_percent"], s["minimum_battery_percent"])
    )
    require(need.get("above_reserve") is True, "measured return energy unavailable or insufficient")


@contextlib.contextmanager
def leg(ops, job, project):
    if job.dry or not job.plan.get("survey"):
        yield
        return
    with locked(ops):
        s = check_leg(ops, job.plan)
        path = session_path(ops, s["exploration_id"])
        s["run_id"] = job.key
        ops.write(path, s)
    try:
        yield
    finally:
        with locked(ops):
            s = ops.read(path)
            s["travel_m"] += job.travel
            s["legs"].append(
                dict(
                    run_id=job.key,
                    state=job.tree.state,
                    distance_m=job.travel,
                    reason=job.tree.reason,
                )
            )
            if s["state"] == "planning":
                if job.tree.state == "done":
                    s["history"].append(xyz(job.pose))
                    if s["pending"]["returning"]:
                        s["state"] = "home"
                else:
                    s["state"] = "paused"
            s.update(pending=None, run_id=None)
            if s["state"] == "planning" and s["continuous"]:
                advance(s, ops, project, rank_local)
            ops.write(path, s)
