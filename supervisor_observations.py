"""Read-only Pi observations. Never import PL (its module body opens hardware)."""

from collections import Counter
from contextlib import closing
import heapq
import http.client
import json
import os
from pathlib import Path
import shutil
import sqlite3
import time

import robot_navigation as nav


def decode(data):
    value = json.loads(data)
    if not isinstance(value, dict):
        raise ValueError("expected an object")
    json.dumps(value, allow_nan=False)
    return value


def read(path):
    try:
        with path.open("rb") as f:
            raw = f.read(1048577)
        if len(raw) <= 1048576:
            return decode(raw)
    except (OSError, ValueError, RecursionError):
        pass
    return {}


def fresh(ts, seconds):
    return nav.number(ts) and 0 <= time.time() - ts <= seconds


def bridge(command):
    if command not in ("get_status", "check_clearance"):
        raise ValueError("read-only bridge")
    try:
        with closing(http.client.HTTPConnection("127.0.0.1", 8765, timeout=0.8)) as conn:
            conn.request(
                "POST", "/command", json.dumps({"cmd": command}), {"Content-Type": "application/json"}
            )
            reply = conn.getresponse()
            if reply.status == 200:
                return decode(reply.read(32768))
    except (OSError, http.client.HTTPException, ValueError, RecursionError):
        pass
    return {}


def watchdog(project):
    try:
        with (project / "motion_events.jsonl").open("rb") as f:
            f.seek(max(0, os.fstat(f.fileno()).st_size - 65536))
            for line in reversed(f.read(65536).splitlines()):
                event = decode(line)
                if event.get("event") == "watchdog_tripped":
                    return "tripped"
                if event.get("event") == "watchdog_poll":
                    if fresh(event.get("ts"), 6):
                        return "reply" if event.get("valid_reply") is True else "invalid"
                    break
    except (OSError, ValueError, RecursionError):
        pass
    return "unknown"


def host(project):
    result = {
        "disk_free_mb": shutil.disk_usage(project).free // (1024 * 1024),
        "load_1m": round(os.getloadavg()[0], 2),
    }
    try:
        result["cpu_temp_c"] = int(Path("/sys/class/thermal/thermal_zone0/temp").read_text()) / 1000
    except (OSError, ValueError):
        result["cpu_temp_c"] = None
    try:
        for line in Path("/proc/meminfo").read_text().splitlines():
            if line.startswith("MemAvailable:"):
                result["ram_available_mb"] = int(line.split()[1]) // 1024
    except (OSError, ValueError, IndexError):
        pass
    return result


def location(project, root):
    cfg = read(project / "localization_config.json")
    loc = read(root / "localization.json")
    source = cfg.get("source")
    unknown = {"valid": False, "configured_map": str(cfg.get("map_id") or "")[:96]}
    if cfg.get("verified") is not True or source not in ("gnss_vo", "rtabmap"):
        return dict(unknown, reason="No verified localization configuration")
    if (
        loc.get("source") != source
        or not isinstance(loc.get("map_id"), str)
        or not loc["map_id"]
        or loc["map_id"] != cfg.get("map_id")
        or loc.get("verified") is not True
    ):
        return dict(unknown, reason="No verified fix matching the configured source and map")
    if loc.get("tracking_ok", True) is not True:
        return dict(unknown, reason="Lost tracking")
    if source == "rtabmap":
        grid = read(root / "local_map.json")
        if grid.get("source") != source or grid.get("timestamp") != loc.get("timestamp"):
            return dict(unknown, reason="No matching map observation")
        if cfg.get("adapter") == "native" and not loc.get("native_session"):
            return dict(unknown, reason="Native session unavailable")
        try:
            now = time.time()
            nav.checked_map(grid, now)
            nav.checked_pose(loc, grid, read(project / "navigation_config.json"), now)
        except ValueError as exc:
            return dict(unknown, reason=str(exc))
    elif (
        not fresh(loc.get("timestamp"), 2)
        or loc.get("tracking_ok") is not True
        or not all(nav.number(loc.get(k)) for k in ("x_m", "y_m", "yaw_deg", "position_error_m"))
        or loc["position_error_m"] < 0
    ):
        return dict(unknown, reason="Invalid GNSS/VO position or tracking lost")
    keys = ("source", "timestamp", "map_id", "x_m", "y_m", "yaw_deg", "position_error_m", "mode")
    return dict(valid=True, **{k: loc[k] for k in keys if k in loc})


CHECKS = {
    "platform": "Check PL3.7 and the local control bridge.",
    "watchdog": "Inspect Mega communication, baud rate and the watchdog log.",
    "base_busy_or_unknown": "Check manual mode, maintenance, stop acknowledgement, pending jobs and scan hold.",
    "depth": "Inspect RealSense frames and camera coverage.",
    "obstacle": "Inspect the obstacle and the stop latch locally.",
    "battery": "Check the LiTime connection and reading timestamp.",
    "reserve": "Check available charge and the configured reserve.",
    "location": "Check the parked camera, selected map, pose uncertainty and tracking.",
    "resources": "Review free disk, memory and Pi cooling.",
    "context": "Reconcile missing or unreadable mission, run or experience records.",
    "interrupted": "Review outstanding work with the operator before creating a new plan.",
    "schedule": "Check supervisor_schedule.json for invalid entries.",
}


def health(project, root):
    faults = []
    status = bridge("get_status")
    depth = bridge("check_clearance")
    poll = watchdog(project)
    if status.get("msg") != "status":
        faults.append("platform")
    if poll != "reply":
        faults.append("watchdog")
    if not (
        status.get("mode") == "MANUAL"
        and status.get("last_cmd") == "S"
        and all(status.get(k) is False for k in ("drive_pending", "maintenance_mode", "metric_active"))
        and "scan_hold" in status
        and status["scan_hold"] is None
        and not os.path.lexists(root / "arm_scan_hold.json")
    ):
        faults.append("base_busy_or_unknown")
    if (
        depth.get("msg") != "clearance"
        or depth.get("fresh") is not True
        or depth.get("state") not in ("clear", "blocked")
    ):
        faults.append("depth")
    if status.get("obstacle_tripped") is not False or depth.get("state") == "blocked":
        faults.append("obstacle")
    battery = read(project / "battery_state.json")
    soc = battery.get("soc_percent")
    envelope = project / "autonomy_envelope.json"
    floor = read(envelope).get("min_soc_percent") if os.path.lexists(envelope) else 20
    if not nav.number(floor) or not 20 <= floor <= 100:
        floor = 100
    if not fresh(battery.get("last_reading_ts"), 30) or not nav.number(soc) or not 0 <= soc <= 100:
        faults.append("battery")
    elif soc <= floor:
        faults.append("reserve")
    system = host(project)
    if (
        system["disk_free_mb"] < 512
        or system.get("ram_available_mb", 128) < 128
        or (system.get("cpu_temp_c") or 0) >= 80
    ):
        faults.append("resources")
    pose = location(project, root)
    if not pose["valid"]:
        faults.append("location")
    return dict(
        observed_at=time.time(),
        faults=faults,
        host=system,
        watchdog=poll,
        arm="unknown_check_with_rover_control",
        platform={
            k: status.get(k)
            for k in (
                "mode",
                "last_cmd",
                "motion_epoch",
                "drive_pending",
                "metric_active",
                "maintenance_mode",
                "obstacle_tripped",
                "gps_pos_ok",
            )
        },
        camera={"fresh": depth.get("fresh") is True, "state": depth.get("state", "unknown")},
        battery={
            k: battery.get(k)
            for k in (
                "soc_percent",
                "last_reading_ts",
                "power_w",
                "voltage_v",
                "current_a",
                "cell_temp_c",
            )
        },
        reserve_percent=floor,
        location=pose,
    )


KINDS = ("robot_learn_from_failure", "robot_record_success", "robot_record_lesson")


def experience(path):
    result = {"source": "absent", "open_tasks": [], "reported_only": True}
    if not os.path.lexists(path):
        return result
    try:
        with closing(sqlite3.connect(path.resolve().as_uri() + "?mode=ro", uri=True, timeout=0.2)) as db:
            db.execute("BEGIN")
            if db.execute(
                "SELECT 1 FROM sqlite_master WHERE type='table' AND name='task_runs'"
            ).fetchone():
                result["open_tasks"] = [
                    str(row[0])[:64]
                    for row in db.execute(
                        "SELECT id FROM task_runs WHERE finished IS NULL ORDER BY started DESC LIMIT 32"
                    )
                ]
            counts = Counter()
            groups = Counter()
            examples = {}
            recent = []
            for ident, kind, ts, raw in db.execute(
                "SELECT id,kind,ts,substr(body,1,256000) FROM records WHERE kind IN (?,?,?) ORDER BY ts DESC,id DESC LIMIT 250",
                KINDS,
            ):
                body = decode(raw)
                category = str(body.get("category") or body.get("tool_name") or "other")[:64]
                counts[kind] += 1
                if kind == KINDS[0]:
                    groups[category] += 1
                    ids = examples.setdefault(category, [])
                    if len(ids) < 3:
                        ids.append(str(ident)[:64])
                if len(recent) < 5:
                    recent.append(
                        dict(
                            id=str(ident)[:64],
                            kind=kind,
                            timestamp=ts if nav.number(ts) else None,
                            title=str(body.get("title") or body.get("lesson") or "")[:120],
                        )
                    )
            result.update(
                source="robot_development",
                recent=recent,
                failures=counts[KINDS[0]],
                successes=counts[KINDS[1]],
                lessons=counts[KINDS[2]],
                failure_groups=groups.most_common(5),
                example_failure_ids=examples[groups.most_common(1)[0][0]] if groups else [],
            )
    except (OSError, sqlite3.Error, ValueError, TypeError, RecursionError):
        result["source"] = "unreadable"
    return result


def context(project, root, history):
    mission = read(project / "mission_state.json")
    status = mission.get("mission_status")
    tasks = mission.get("tasks")
    valid = (
        status in ("running", "paused", "cancelled", "completed", "not_started")
        and isinstance(tasks, list)
        and all(isinstance(t, dict) for t in tasks)
    )
    idx = mission.get("current_index")
    current = tasks[idx] if valid and type(idx) is int and 0 <= idx < len(tasks) else {}
    marker = root / "active_task_run.json"
    active = os.path.lexists(marker)
    run = read(marker).get("run_id") if active else None
    # The executor owns the marker. Never clear it or mark jobs complete here.
    recent = []
    incomplete = False
    try:
        newest = heapq.nlargest(
            5, (root / "task_runs").glob("*.json"), key=lambda p: p.stat().st_mtime_ns
        )
        for path in newest:
            row = read(path)
            if row.get("run_id") != path.stem or not isinstance(row.get("state"), str):
                incomplete = True
                continue
            if row.get("dry_run") is not True:
                recent.append({"run_id": path.stem[:64], "state": row["state"][:32]})
    except OSError:
        incomplete = True
    open_tasks = history["open_tasks"]
    return dict(
        mission_status=status if valid else "unknown",
        current_task={key: str(current[key])[:96] for key in ("id", "type", "status") if key in current},
        active_run_id=str(run)[:64] if run else None,
        open_tasks=open_tasks,
        recent_runs=recent,
        unknown=incomplete or not valid or history["source"] == "unreadable" or (active and not run),
        review_required=bool(
            active
            or open_tasks
            or any(r["state"] == "running" for r in recent)
            or status in ("running", "paused")
        ),
    )
