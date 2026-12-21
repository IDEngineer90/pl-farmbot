"""Supervise native RTAB-Map and publish Phase 4 snapshots. No motor interface."""

import argparse
import fcntl
import json
import math
import os
from pathlib import Path
import re
import secrets
import signal
import sqlite3
import subprocess
import tempfile
import time

import numpy as np
from localization_producer import publish, runtime, read_config, rtab_snapshot
from robot_navigation import number
from . import clearance, rgbd
from .frame_feed import runtime_dir


def parse(packet):
    header, body = packet.split(b"\n", 1)
    magic, token, session, seq, stamp, grid, fix, res, x, y, w, h, *v = header.decode(
        "ascii"
    ).split()
    w, h = int(w), int(h)
    values = list(map(float, [stamp, grid, fix, res, x, y, *v]))
    if (
        magic != "PLMAP1"
        or not all(re.fullmatch("[0-9a-f]{32}", s) for s in (token, session))
        or not all(map(math.isfinite, values))
        or len(v) != 12
        or not 1 <= w <= 256
        or not 1 <= h <= 256
        or len(body) != w * h
        or int(seq) < 1
    ):
        raise ValueError("invalid mapping packet")
    cells = np.frombuffer(body, np.int8)
    if not np.isin(cells, [-1, 0, 100]).all():
        raise ValueError("invalid occupancy")
    return token, session, int(seq), *values[:6], w, h, values[6:12], values[12:], cells


def delta(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1]), abs(math.remainder(a[5] - b[5], 2 * math.pi))


class Tracker:
    def __init__(self, cfg, token, mode):
        self.cfg, self.token, self.mode = cfg, token, mode
        self.last = None
        self.distance = 0.0
        self.rotation = 0.0

    def snapshot(self, packet, now):
        token, session, n, stamp, grid, fix, res, x, y, w, h, base, odom, cells = parse(packet)
        if (
            token != self.token
            or not 0 <= now - stamp <= 0.5
            or not 0 <= stamp - grid <= 1
            or not 0 <= stamp - fix <= 2
            or grid > stamp
        ):
            raise ValueError("stale or mismatched tracking")
        if self.last:
            key, prev, ts, p, q = self.last
            dt = stamp - ts
            if session != key or n <= prev or not 0 < dt <= 0.75:
                raise ValueError("camera changed or tracking gap")
            d, a = delta(odom, q)

            # Map correction is not physical travel. A discontinuity requires
            # a new session and fresh review, even after valid loop closure.
            def correction(b, o):
                yaw = b[5] - o[5]
                c, s = math.cos(yaw), math.sin(yaw)
                return [b[0] - c * o[0] + s * o[1], b[1] - s * o[0] - c * o[1], 0, 0, 0, yaw]

            # Compare both transforms at the current body position.
            u = correction(p, q)
            c, s = math.cos(u[5]), math.sin(u[5])
            predicted = [
                u[0] + c * odom[0] - s * odom[1],
                u[1] + s * odom[0] + c * odom[1],
                0,
                0,
                0,
                u[5] + odom[5],
            ]
            jump, turn = delta(base, predicted)
            if (
                d > 0.05 + dt
                or a > 0.1 + 2 * dt
                or jump > self.cfg["position_error_m"]
                or turn > math.radians(10)
            ):
                raise ValueError("pose discontinuity")
            self.distance += d
            self.rotation += math.degrees(a)
        self.last = session, n, stamp, base, odom
        cfg = self.cfg
        data, loc = rtab_snapshot(
            cfg,
            stamp,
            cfg["frame"],
            res,
            w,
            h,
            [x, y],
            cells,
            (base[0], base[1], math.degrees(base[5])),
            now,
        )
        for record in (data, loc):
            record.update(
                native_session=token,
                camera_session=session,
                sequence=n,
                grid_timestamp=grid,
                fix_timestamp=fix,
            )
        loc.update(
            odom_xy_m=odom[:2],
            tracking_ok=True,
            z_m=base[2],
            distance_travelled_m=self.distance,
            rotation_travelled_deg=self.rotation,
            mode=self.mode,
        )
        return data, loc


def invalidate(root, reason, token):
    bad = dict(
        verified=False,
        tracking_ok=False,
        native_session=token,
        reason=reason,
        timestamp=time.time(),
    )
    for name in ("localization", "local_map", "mapping_status", "depth_sweep"):
        publish(root / (name + ".json"), bad)


def publish_pair(root, data, loc):
    # Each file is atomic. Readers reject mismatched sequence, session or stamp.
    publish(root / "local_map.json", data)
    publish(root / "localization.json", loc)
    publish(
        root / "mapping_status.json",
        dict(
            loc,
            tracking=True,
            localization_valid=loc["verified"],
            position_m=dict(x=loc["x_m"], y=loc["y_m"], z=loc["z_m"]),
            execution_allowed=False,
        ),
    )


def validate(cfg):
    if (
        cfg.get("source") != "rtabmap"
        or cfg.get("adapter") != "native"
        or not re.fullmatch("[0-9]+", cfg["camera_serial"])
        or not cfg["map_id"]
        or not number(cfg.get("position_error_m"))
        or not 0 < cfg["position_error_m"] <= 0.5
        or not cfg["frame"]
        or cfg["frame"] == cfg["base_frame"]
    ):
        raise ValueError("configure native RTAB-Map, camera serial, frames and error bound")
    r, t = clearance.mount(cfg)
    clearance.volume(cfg)
    return [str(x) for x in np.column_stack((r, t)).ravel()]


def copy_db(source, target):
    if not source.is_file() or target.exists():
        raise ValueError("require existing source and new destination")
    from contextlib import closing

    with closing(sqlite3.connect(source.resolve().as_uri() + "?mode=ro", uri=True)) as src:
        tables = {r[0] for r in src.execute("SELECT name FROM sqlite_master WHERE type='table'")}
        if (
            not {"Node", "Data", "Admin"} <= tables
            or not src.execute("SELECT 1 FROM Node LIMIT 1").fetchone()
        ):
            raise ValueError("expected populated RTAB-Map database")
        target.touch(mode=0o600, exist_ok=False)
        try:
            with closing(sqlite3.connect(target)) as dst:
                src.backup(dst)
        except Exception:
            target.unlink(missing_ok=True)
            raise


def monitor(proc, directory, root, cfg, token, mode):
    tracker = Tracker(cfg, token, mode)
    last_scan = last_track = None
    scan_version = None
    started = time.monotonic()
    active = directory / "capture.enabled"
    session = None
    while proc.poll() is None:
        if not active.exists() or active.read_text().strip() != token:
            return
        if (directory / ("stop." + token)).exists():
            return
        time.sleep(0.02)
        now = time.time()
        scan = directory / "rgbd.bin"
        if scan.exists() and (version := scan.stat().st_mtime_ns) != scan_version:
            scan_version = version
            session_id, tag, n, stamp, serial, intr, raw = rgbd.unpack(scan.read_bytes())
            if tag == token and n != last_scan:
                if (
                    serial != cfg["camera_serial"]
                    or session not in (None, session_id)
                    or not 0 <= time.time() - stamp <= 0.25
                    or (last_scan and n < last_scan)
                ):
                    raise ValueError("invalid or expired depth feed")
                session = session_id
                last_scan = n
                coverage = clearance.assess(raw, intr, cfg)
                publish(
                    root / "depth_sweep.json",
                    dict(
                        timestamp=stamp,
                        native_session=tag,
                        camera_session=session,
                        sequence=n,
                        states=coverage,
                    ),
                )
        path = directory / "tracking.bin"
        if path.exists():
            packet = path.read_bytes()
            if packet.startswith(b"PLMAP1 " + token.encode() + b" "):
                frame = int(packet.split(b" ", 4)[3])
                if frame != last_track and session:
                    data, pose = tracker.snapshot(packet, time.time())
                    if pose["camera_session"] != session or read_config() != cfg:
                        raise ValueError("changed camera calibration or session")
                    publish_pair(root, data, pose)
                    last_track = frame
        if tracker.last and now - tracker.last[2] > 0.5:
            raise ValueError("no fresh tracking")
        if not last_track and time.monotonic() - started > 60:
            raise ValueError("no synchronized frame or localization match within 60s")
    raise RuntimeError(f"worker exited with status {proc.returncode}")


def run(worker, db, mode):
    cfg = read_config()
    matrix = validate(cfg)
    if db.stem != cfg["map_id"] or db.is_symlink():
        raise ValueError("database basename must match the configured map_id")
    root = runtime()
    directory = runtime_dir()
    directory.mkdir(parents=True, exist_ok=True, mode=0o700)
    root.mkdir(parents=True, exist_ok=True)
    marker = directory / "capture.enabled"
    token = secrets.token_hex(16)
    with (root / "native.lock").open("a") as lock, tempfile.TemporaryDirectory() as tmp:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        if mode == "localize":
            clone = Path(tmp) / "localization.db"
            copy_db(db, clone)
            db = clone
        elif mode != "new" or db.exists():
            raise ValueError("new map needs an unused database path")
        with marker.open("x") as f:
            f.write(token)
        proc = None
        reason = "stopped by operator"
        try:
            invalidate(root, "waiting for tracking", token)
            proc = subprocess.Popen(
                [worker, directory, db, mode, token, cfg["camera_serial"], *matrix]
            )
            monitor(proc, directory, root, cfg, token, mode)
        except Exception as exc:
            reason = str(exc)
            raise
        finally:
            if marker.exists() and marker.read_text().strip() == token:
                marker.unlink()
            try:
                invalidate(root, reason, token)
                (directory / ("stop." + token)).unlink(missing_ok=True)
            finally:
                if proc is not None:
                    if proc.poll() is None:
                        proc.terminate()
                    proc.wait()


def main():
    p = argparse.ArgumentParser()
    p.add_argument("mode", choices=["new", "localize"])
    p.add_argument("database", type=Path)
    p.add_argument("--worker", type=Path, default=Path("build/mapping/pl_rgbd_worker"))
    p.add_argument("--park-confirmed", action="store_true", required=True)
    args = p.parse_args()

    def stop(*_):
        raise KeyboardInterrupt()

    signal.signal(signal.SIGTERM, stop)
    try:
        run(args.worker.resolve(), args.database, args.mode)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
