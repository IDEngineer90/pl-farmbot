"""Supervise native RTAB-Map and publish Phase 4 snapshots. No motor interface."""

import argparse
from contextlib import ExitStack
import json
import math
import os
from pathlib import Path
import re
import secrets
import signal
import subprocess
import tempfile
import time

import numpy as np
from localization_producer import publish, runtime, read_config, rtab_snapshot
from robot_navigation import number
from . import clearance, rgbd, sessions
from .sessions import copy_db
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


def monitor(proc, directory, root, cfg, token, mode, stopping=lambda: False):
    tracker = Tracker(cfg, token, mode)
    last_scan = last_track = None
    scan_version = None
    started = time.monotonic()
    active = directory / "capture.enabled"
    session = None
    while proc.poll() is None:
        if not active.exists() or active.read_text().strip() != token:
            return False
        if stopping() or (directory / ("stop." + token)).exists():
            return bool(tracker.last and 0 <= time.time() - tracker.last[2] <= 0.5)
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


def run(worker, db, mode, stopping=lambda: False, token=None):
    cfg = read_config()
    matrix = validate(cfg)
    if db.stem != cfg["map_id"] or db.is_symlink():
        raise ValueError("database basename must match the configured map_id")
    if mode == "extend" and cfg.get("verified") is not False:
        raise ValueError("set localization verified=false before extending a map")
    root = runtime()
    directory = runtime_dir()
    directory.mkdir(parents=True, exist_ok=True, mode=0o700)
    marker = directory / "capture.enabled"
    if token is None:
        token = secrets.token_hex(16)
    if not re.fullmatch("[0-9a-f]{32}", token):
        raise ValueError("invalid native session ID")
    receipt = {}
    with sessions.exclusive(root):
        if marker.exists():
            raise ValueError("capture already active")
        invalidate(root, "preparing database", token)
        reason = "stopped by operator"
        try:
            with ExitStack() as stack:
                if mode == "localize":
                    clone = (
                        Path(stack.enter_context(tempfile.TemporaryDirectory())) / "localization.db"
                    )
                    copy_db(db, clone)
                    db = clone
                elif mode == "extend":
                    db, receipt = stack.enter_context(sessions.extension(db))
                elif mode == "new":
                    sessions.closed(db, fresh=True)
                else:
                    raise ValueError("unknown mapping mode")
                if stopping() or read_config() != cfg:
                    raise ValueError("cancelled or changed configuration")
                with marker.open("x") as f:
                    f.write(token)
                proc = None
                try:
                    invalidate(root, "waiting for tracking", token)
                    proc = subprocess.Popen(
                        [worker, directory, db, mode, token, cfg["camera_serial"], *matrix],
                        start_new_session=True,
                    )
                    clean = monitor(proc, directory, root, cfg, token, mode, stopping)
                finally:
                    try:
                        if marker.exists() and marker.read_text().strip() == token:
                            marker.unlink()
                        (directory / ("stop." + token)).unlink(missing_ok=True)
                        invalidate(root, "closing database", token)
                    finally:
                        if proc is not None:
                            if proc.poll() is None:
                                proc.terminate()
                            code = proc.wait()
                if code:
                    raise RuntimeError(f"worker failed on close ({code})")
                if mode == "extend" and (not clean or read_config() != cfg):
                    raise ValueError("extension discarded without fresh tracking and clean stop")
        except BaseException as exc:
            reason = str(exc) or "interrupted"
            raise
        finally:
            invalidate(root, reason, token)
            publish(
                root / "mapping_status.json",
                dict(
                    receipt,
                    mode=mode,
                    name=cfg["map_id"],
                    verified=False,
                    tracking=False,
                    native_session=token,
                    reason=reason,
                    closed=True,
                    timestamp=time.time(),
                    execution_allowed=False,
                ),
            )
    return receipt


def main():
    p = argparse.ArgumentParser()
    p.add_argument("mode", choices=["new", "localize", "extend"])
    p.add_argument("database", type=Path)
    p.add_argument("--worker", type=Path, default=Path("build/mapping/pl_rgbd_worker"))
    p.add_argument("--park-confirmed", action="store_true", required=True)
    p.add_argument("--native-session")
    args = p.parse_args()

    stopped = False

    def stop(signum, _frame):
        nonlocal stopped
        if signum == signal.SIGTERM:
            raise SystemExit("terminated")
        stopped = True

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    result = run(
        args.worker.resolve(), args.database, args.mode, lambda: stopped, args.native_session
    )
    if result:
        print(json.dumps(result))


if __name__ == "__main__":
    main()
