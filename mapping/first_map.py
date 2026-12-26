"""Bounded first-map survey. The incomplete map is advisory, never verified.

Only the existing live depth swept-volume check may clear newly occupied
space. The local reviewer approves the motion envelope, not the unfinished
map. No motor IO or AI in this module.
"""
import argparse
import json
import math
import os
from pathlib import Path
import sys
import time

import numpy as np

import robot_navigation as nav
from autonomy_envelope import check_config, require
from robot_trajectory import fingerprint
from . import clearance

FLAG = "allow_first_map_survey"
SWITCH = "ROVER_FIRST_MAP_LIVE"
ACTIVE = "first_map_active.json"
CONFIGS = ("autonomy_envelope", "localization_config", "navigation_config")
WINDOW_S = 0.30
PULSE_S = 0.12


def read(path):
    return json.loads(Path(path).read_text())


def config(project, now):
    files = {k: read(Path(project) / (k + ".json")) for k in CONFIGS}
    env, loc, nc = [files[k] for k in CONFIGS]
    check_config(env, now, dispatch_flag=FLAG)
    require(
        env.get("allow_live_dispatch") is False
        and loc.get("verified") is False
        and loc.get("source") == env["source"] == "rtabmap"
        and loc.get("adapter") == "native"
        and loc.get("map_id") == env["map_id"],
        "first-map survey requires an unverified native map and normal dispatch disabled",
    )
    clearance.mount(loc)
    clearance.guard_config(loc, env, nc)
    require(
        nav.number(nc.get("footprint_radius_m")) and nc["footprint_radius_m"] > 0
        and nav.number(nc.get("max_pose_error_m"))
        and nav.number(loc.get("position_error_m"))
        and 0 < loc["position_error_m"] <= nc["max_pose_error_m"] <= 0.5,
        "measured preliminary pose error and footprint required",
    )
    require(
        nav.number(env.get("first_map_clearance_m"))
        and 1.0 <= env["first_map_clearance_m"] <= 6
        and nav.number(env.get("first_map_settle_s"))
        and 0.25 <= env["first_map_settle_s"] <= 5
        and type(env.get("first_map_max_steps")) is int
        and 1 <= env["first_map_max_steps"] <= 500
        and nav.number(env.get("first_map_max_rotation_deg"))
        and 0 < env["first_map_max_rotation_deg"] <= 720
        and all(a < b for a, b in zip(env["geofence_m"]["min"], env["geofence_m"]["max"])),
        "review sector clearance, settling time, step/turn budgets and geofence",
    )
    return files


def signature(files):
    return {key: fingerprint(value) for key, value in files.items()}


def pose_ok(pose, files, now):
    env = files["autonomy_envelope"]
    require(
        pose.get("verified") is False
        and pose.get("tracking_ok") is True
        and pose.get("tracking") is True
        and pose.get("mode") == "new"
        and pose.get("map_id") == env["map_id"]
        and pose.get("source") == "rtabmap"
        and all(isinstance(pose.get(k), str) and pose[k] for k in ("native_session", "camera_session"))
        and all(nav.number(pose.get(k)) for k in (
            "x_m", "y_m", "yaw_deg", "timestamp", "position_error_m",
            "distance_travelled_m", "rotation_travelled_deg", "grid_timestamp",
        ))
        and type(pose.get("sequence")) is int and pose["sequence"] > 0
        and pose["position_error_m"] == files["localization_config"]["position_error_m"]
        and pose["distance_travelled_m"] >= 0 and pose["rotation_travelled_deg"] >= 0
        and 0 <= now - pose["timestamp"] <= env["max_pose_age_s"]
        and 0 <= now - pose["grid_timestamp"] <= 1.5,
        "fresh tracked, unverified first-map session required",
    )


def linked(pose, binding):
    require(
        all(pose[k] == binding[k] for k in ("native_session", "camera_session", "map_id")),
        "survey session changed",
    )


def travel(pose, active):
    distance = pose["distance_travelled_m"] - active["distance_start"]
    rotation = pose["rotation_travelled_deg"] - active["rotation_start"]
    require(distance >= 0 and rotation >= 0, "odometry reset")
    return distance, rotation


def motion_bounds(pose, active, files, now, code):
    env = files["autonomy_envelope"]
    linked(pose, active)
    distance, rotation = travel(pose, active)
    require(now < active["expires_at"], "survey time limit reached")
    # Reserve room for actual stopping even if the last pulse expires.
    reserve = max(env["stopping_margin_m"], env["drive_speed_mps"] * 0.55)
    require(distance + reserve < env["max_distance_m"], "survey distance limit reached")
    if code in ("L", "R"):
        turn_reserve = math.degrees(env["turn_rate_radps"] * (0.55 + env["first_map_settle_s"]))
        require(rotation + turn_reserve < env["first_map_max_rotation_deg"], "survey rotation limit reached")
    radius = (files["navigation_config"]["footprint_radius_m"]
              + files["navigation_config"]["max_pose_error_m"]
              + max(files["localization_config"]["sweep"]["margin_m"], reserve))
    for axis, x in enumerate((pose["x_m"], pose["y_m"])):
        require(
            env["geofence_m"]["min"][axis] + radius <= x
            <= env["geofence_m"]["max"][axis] - radius,
            "survey footprint or stopping zone outside reviewed fence",
        )


def available(pose, sweep, files, active, now):
    pose_ok(pose, files, now)
    choices = []
    for code in "FLR":
        try:
            motion_bounds(pose, active, files, now, code)
            clearance.require_sweep(sweep, pose, code, now)
        except (ValueError, KeyError, TypeError):
            continue
        choices.append(code)
    return choices


def select(data, pose, options, history, files, now):
    """Prefer a heading exposing unexplored cells, penalize repeat views.

    The grid is used only to choose among already depth-cleared actions.
    Even a clear-looking map never clears a direction. Unknown space is not
    assumed free: the independent live sweep is mandatory on every pulse.
    """
    grid = nav.checked_map(data, now, provisional=True)
    require(
        all(data.get(k) == pose.get(k) for k in (
            "map_id", "native_session", "camera_session", "sequence", "timestamp", "grid_timestamp"
        )) and data.get("source") == "rtabmap",
        "mixed survey grid and pose",
    )
    if not options:
        return None
    x, y = pose["x_m"], pose["y_m"]
    yaw = pose["yaw_deg"]
    yy, xx = np.indices(grid.shape)
    dx = data["origin_m"][0] + (xx + .5) * data["resolution_m"] - x
    dy = data["origin_m"][1] + (yy + .5) * data["resolution_m"] - y
    dist = np.hypot(dx, dy)
    angle = np.degrees(np.arctan2(dy, dx))
    scores = {}
    # A conflicting occupied map cell is also a veto; unknown map cells
    # never grant authority and may only be entered after live depth sees
    # the newly occupied volume. Inflate the map evidence for pose/cell error.
    f, b, w, _, margin, _ = clearance.volume(files["localization_config"])
    pad = files["navigation_config"]["max_pose_error_m"] + data["resolution_m"] / math.sqrt(2)
    c, sn = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    bx, by = c * dx + sn * dy, -sn * dx + c * dy
    outside = (bx >= f - pad) | (bx <= -b + pad) | (np.abs(by) >= w - pad)
    forward = (bx >= f - pad) & (bx <= f + margin + pad) & (np.abs(by) <= w + margin + pad)
    turn = outside & (dist <= math.hypot(max(f, b), w) + margin + pad)
    for code in options:
        if np.any((grid == 1) & (forward if code == "F" else turn)):
            continue
        heading = yaw + {"F": 0, "L": 60, "R": -60}[code]
        cone = np.abs((angle - heading + 180) % 360 - 180) <= 40
        interest = int(np.count_nonzero(cone & (grid == -1) & (dist <= 3)))
        repeats = sum(
            math.hypot(x - p[0], y - p[1]) < .15
            and abs(math.remainder(heading - p[2], 360)) < 30 for p in history[-80:]
        )
        # Prefer forward on equal evidence. Never reverse into blind space.
        scores[code] = math.log1p(interest) - repeats * 0.35 + (1.5 if code == "F" else 0)
    return max(scores, key=scores.get) if scores else None


def check_active(doc, status, root, project, now):
    """Independent PL-side check; called at admission and while moving."""
    require(os.getenv(SWITCH) == "1" and os.getenv("ROVER_PHASE4_LIVE") != "1",
            "first-map PL switch not enabled exclusively")
    files = config(project, now)
    active = read(Path(root) / ACTIVE)
    require(
        doc.get("first_map") is True
        and active.get("run_id") == doc.get("run_id")
        and active.get("epoch") == doc.get("epoch")
        and active.get("native_session") == doc.get("native_session")
        and active.get("configs") == signature(files)
        and active.get("lease_digest") == fingerprint(read(Path(root) / "control.json"))
        and not (Path(root) / "first_map_cancels" / (active["run_id"] + ".json")).exists(),
        "no matching active reviewed survey",
    )
    pose_ok(status, files, now)
    motion_bounds(status, active, files, now, doc["code"])
    battery = read(Path(project) / "battery_state.json")
    require(
        nav.number(battery.get("last_reading_ts"))
        and 0 <= now - battery["last_reading_ts"] <= 30
        and nav.number(battery.get("soc_percent"))
        and files["autonomy_envelope"]["min_soc_percent"] < battery["soc_percent"] <= 100,
        "battery stale or below reserve",
    )


def review(plan_id, expected):
    # Same local review convention as Phase 4. The LLM never creates grants.
    project = Path(os.environ.get("ROVER_PROJECT_DIR", ".")).resolve()
    sys.path.insert(0, str(project / "hermes_plugin" / "rover_control"))
    import operator_store as ops
    with ops.action_lock():
        plan = ops.load_plan(plan_id)
        files = config(project, time.time())
        require(plan["kind"] == "first_map_survey" and plan["plan_sha256"] == expected,
                "review exact first-map plan digest")
        require(plan["configs"] == signature(files) and ops.lease()
                and plan["lease_digest"] == fingerprint(ops.lease()),
                "commissioning or lease changed")
        pose = read(ops.ROOT / "mapping_status.json")
        pose_ok(pose, files, time.time())
        linked(pose, plan)
        print(json.dumps({"plan": plan, "limits": files["autonomy_envelope"]}, indent=2))
        if input("Robot isolated test area checked, park and E-stop verified? Type AUTHORIZE FIRST MAP: ") != "AUTHORIZE FIRST MAP":
            raise SystemExit("No grant issued")
        ops.write(ops.plan_path(plan_id, "first_map_grants"),
                  {"plan_sha256": expected, "reviewed_at": time.time()})


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Local first-map review; no motion.")
    parser.add_argument("plan_id")
    parser.add_argument("plan_sha256")
    args = parser.parse_args()
    review(args.plan_id, args.plan_sha256)
