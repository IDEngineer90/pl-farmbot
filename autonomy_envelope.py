"""Local review and continuous checks for supervised base navigation.

Run from the same checkout and runtime as Hermes. No plugin writes grants.
"""

import argparse
import json
import math
import os
from pathlib import Path
import time
from datetime import datetime

import numpy as np
import robot_navigation as nav
from robot_trajectory import fingerprint


def require(ok, reason):
    if not ok:
        raise ValueError(reason)


def check_goal(params):
    goal = params.get("goal")
    require(
        isinstance(goal, dict)
        and set(goal) == {"x_m", "y_m", "yaw_deg"}
        and all(map(nav.number, goal.values()))
        and abs(goal["yaw_deg"]) <= 360,
        "expected finite x_m, y_m, yaw_deg",
    )
    v, t = params.get("max_speed_mps", 0.2), params.get("tolerance_m", 0.1)
    require(
        nav.number(v) and 0.01 <= v <= 0.5 and nav.number(t) and 0.02 <= t <= 0.5,
        "invalid speed or tolerance",
    )
    return goal, v, t


def check_config(env, now, *, dispatch_flag="allow_live_dispatch"):
    require(
        env.get("verified") is True
        and env.get(dispatch_flag) is True
        and isinstance(env.get("reviewed_by"), str)
        and env["reviewed_by"].strip(),
        "local operator review required",
    )
    expiry = datetime.fromisoformat(env["expires_utc"].replace("Z", "+00:00"))
    require(expiry.tzinfo is not None and expiry.timestamp() > now, "expired envelope")
    for key, lo, hi in (
        ("drive_speed_mps", 0.01, 0.5),
        ("max_speed_mps", 0.01, 0.5),
        ("max_distance_m", 0.1, 100),
        ("max_duration_s", 1, 300),
        ("min_soc_percent", 20, 100),
        ("stopping_margin_m", 0.01, 2),
        ("max_pose_age_s", 0.05, 0.75),
        ("turn_rate_radps", 0.01, 1.5),
    ):
        require(nav.number(env.get(key)) and lo <= env[key] <= hi, "invalid " + key)
    require(
        env["drive_speed_mps"] <= env["max_speed_mps"]
        and type(env["precision"]) is bool
        and env["map_id"]
        and env["source"] in ("gnss_vo", "rtabmap"),
        "unreviewed drive or map",
    )
    for key, size in (("park_joints", 6), ("park_ext_axes", 3)):
        require(len(env[key]) == size and all(map(nav.number, env[key])), "missing parked pose")
    for key in ("min", "max"):
        xy = env["geofence_m"][key]
        require(len(xy) == 2 and all(map(nav.number, xy)), "invalid geofence")


def arm_parked(snapshot, env, tol=0.1):
    """True if `snapshot` (core._checked_snapshot()'s joints/ext_axes) matches
    the commissioned park_joints/park_ext_axes within `tol` degrees/units -
    the one definition of "parked" shared by approval()'s pre-dispatch check
    and anything else that needs to know the arm/carriage hasn't moved off
    its calibrated mapping-camera reference pose."""
    for key, expected in (("joints", "park_joints"), ("ext_axes", "park_ext_axes")):
        snap, want = snapshot.get(key), env.get(expected)
        if (
            not isinstance(snap, (list, tuple))
            or not isinstance(want, (list, tuple))
            or len(snap) != len(want)
            or not all(nav.number(a) and nav.number(b) and abs(a - b) <= tol for a, b in zip(snap, want))
        ):
            return False
    return True


def checked_grid(env, data, pose, cfg, now):
    check_config(env, now)
    grid = nav.checked_map(data, now)
    radius = nav.checked_pose(pose, data, cfg, now) + env["stopping_margin_m"]
    require(
        data["map_id"] == env["map_id"]
        and pose.get("source") == env["source"]
        and 0 <= now - pose["timestamp"] <= env["max_pose_age_s"],
        "wrong or stale pose source",
    )
    if env["source"] == "gnss_vo":
        require(
            pose.get("tracking_ok") is True and pose.get("fix_quality") == 4,
            "camera tracking and RTK fix required",
        )
    else:
        require(
            data.get("source") == "rtabmap" and pose["timestamp"] == data["timestamp"],
            "map and RTAB pose stamps differ",
        )
    safe = nav.safe_cells(grid, data["resolution_m"], radius)
    # Exclude cells whose entire area plus the swept radius is not inside.
    yy, xx = np.indices(grid.shape)
    for i, c in enumerate((xx, yy)):
        lo = data["origin_m"][i] + c * data["resolution_m"]
        safe &= lo - radius >= env["geofence_m"]["min"][i]
        safe &= lo + data["resolution_m"] + radius <= env["geofence_m"]["max"][i]
    require(nav.free(safe, nav.cell(data, [pose["x_m"], pose["y_m"]])), "unsafe start")
    return safe


def inside_route(safe, data, points, remaining):
    """Check path including shortcuts across corners and accumulated distance."""
    res = data["resolution_m"]
    for a, b in zip(points, points[1:]):
        length = math.dist(a, b)
        remaining -= length
        if remaining < -1e-7:
            return False
        n = max(1, math.ceil(length / (res * 0.3)))
        prev = nav.cell(data, a)
        for k in range(1, n + 1):
            cell = nav.cell(data, [a[i] + (b[i] - a[i]) * k / n for i in range(2)])
            if not all(nav.free(safe, p) for p in (cell, (cell[0], prev[1]), (prev[0], cell[1]))):
                return False
            prev = cell
    return True


def review(plan_id, expected):
    # A local operator must independently inspect this exact task. Runtime
    # permissions are cooperative, as in operator_store, not a sandbox.
    import sys

    if "rover_control.operator_store" in sys.modules:
        from rover_control import operator_store as ops
    else:
        sys.path.insert(0, str(Path(__file__).resolve().parent / "hermes_plugin" / "rover_control"))
        import operator_store as ops
    project = Path(os.getenv("ROVER_PROJECT_DIR", "."))
    with ops.action_lock():
        plan = ops.load_plan(plan_id)
        require(
            plan["kind"] == "phase4_task" and plan["plan_sha256"] == expected,
            "review the exact task digest",
        )
        env = ops.read(project / "autonomy_envelope.json")
        check_config(env, time.time())
        require(
            plan["envelope"] == fingerprint(env)
            and plan["epoch"]
            and plan["navigation"] == fingerprint(ops.read(project / "navigation_config.json"))
            and plan["localizer"] == fingerprint(ops.read(project / "localization_config.json"))
            and ops.lease()
            and plan["lease"] == ops.public_lease(),
            "changed configuration or lease",
        )
        print(json.dumps(plan, indent=2))
        phrase = "AUTHORIZE"
        if plan.get("mission"):
            require(
                env.get("allow_continuous_navigation") is True,
                "continuous navigation not commissioned",
            )
            print(
                "One bounded mission. The Pi may select subsequent viewpoints inside "
                "the reviewed geofence without further prompts. Stops on any failed check."
            )
            phrase = "AUTHORIZE SURVEY"
        if (
            input(f"Authorize this exact tree and bounded replanning once? Type {phrase}: ")
            != phrase
        ):
            raise SystemExit("No grant issued")
        ops.write(
            ops.plan_path(plan_id, "task_grants"),
            {
                "plan_sha256": expected,
                "reviewed_at": time.time(),
                "continuous_navigation": bool(plan.get("mission")),
            },
        )


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("plan_id")
    parser.add_argument("plan_sha256")
    args = parser.parse_args()
    review(args.plan_id, args.plan_sha256)
