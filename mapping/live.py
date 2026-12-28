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
from urllib.request import Request, urlopen

import numpy as np
from localization_producer import publish, runtime, read_config, rtab_snapshot
from robot_navigation import number
from . import clearance, rgbd, sessions
from .sessions import copy_db
from .frame_feed import runtime_dir

DEFAULT_MODE = "localize"
WRITE_MODES = ("new", "extend")
COMMISSIONING_MODE = "commissioning"
RECORD_MODES = (*WRITE_MODES, COMMISSIONING_MODE)


def commissioning_database(root, name):
    """A camera-only recording is deliberately NOT an operational map."""
    parent = Path(root) / "rtabmap"
    folder = parent / "commissioning"
    if parent.is_symlink() or folder.is_symlink():
        raise ValueError("refusing linked commissioning map folder")
    return sessions.database(folder, name)


def commissioning_epoch(status, cfg):
    """Read-only PL admission. Operator must separately isolate all actuators.

    PL's obstacle event latches a previous interrupted drive even after the
    camera sectors become clear. Stationary diagnostics neither acknowledge
    nor clear that latch; bind its current value alongside the motion epoch.
    """
    expected = dict(
        msg="status", native_rgbd=True, mode="MANUAL", last_cmd="S",
        phase4_live=False, first_map_live=False, drive_pending=False,
        metric_active=False, maintenance_mode=False, scan_hold=None,
        camera_serial=cfg["camera_serial"],
    )
    failed = []
    for key, value in expected.items():
        if key not in status or (
            status[key] is not value if value is None or type(value) is bool
            else status[key] != value
        ):
            failed.append(key)
    if type(status.get("obstacle_tripped")) is not bool:
        failed.append("obstacle_tripped")
    if not isinstance(status.get("motion_epoch"), str) or not status["motion_epoch"]:
        failed.append("motion_epoch")
    if failed:
        raise ValueError("stationary commissioning admission failed: " + ", ".join(failed))
    return status["motion_epoch"], status["obstacle_tripped"]


def read_commissioning_epoch(cfg):
    request = Request(
        "http://127.0.0.1:8765/command",
        data=b'{"cmd":"get_status"}',
        headers={"Content-Type": "application/json"},
    )
    with urlopen(request, timeout=1) as response:
        return commissioning_epoch(json.load(response), cfg)


def require_commissioning_stationary(cfg, epoch, root):
    if (
        read_commissioning_epoch(cfg) != epoch
        or (root / "arm_scan_hold.json").exists()
        or read_config() != cfg
    ):
        raise ValueError("commissioning interrupted: motion epoch, obstacle latch, arm scan hold or configuration changed")


def check_request(cfg, db, mode, mapping_confirmed, *, drives_isolated=False):
    """Shared admission for Hermes and direct supervisor starts. Never infer a write."""
    if mode not in (DEFAULT_MODE, *RECORD_MODES):
        raise ValueError("unknown native mode")
    if db.name != cfg["map_id"] + ".db" or db.is_symlink():
        raise ValueError("database must match configured map_id and use .db")
    if mode == COMMISSIONING_MODE:
        if drives_isolated is not True:
            raise ValueError("operator must confirm all actuators isolated and arm mechanically secured")
        if db.absolute() != commissioning_database(runtime(), cfg["map_id"]).absolute():
            raise ValueError("commissioning requires the separate commissioning database path")
        validate(cfg, mode)
    elif drives_isolated is not False or "commissioning" in db.resolve().parent.parts:
        raise ValueError("commissioning database/confirmation cannot be used for operational mapping")
    if mode in RECORD_MODES and mapping_confirmed is not True:
        raise ValueError("explicit mapping confirmation required for creation or extension")
    if mode == DEFAULT_MODE and mapping_confirmed is not False:
        raise ValueError("localization does not accept mapping confirmation")
    if mode in RECORD_MODES and cfg.get("verified") is not False:
        raise ValueError("set localization verified=false before creating or extending a map")
    if mode == DEFAULT_MODE and not db.exists():
        raise ValueError(
            "saved map missing, check map_id and restore a backup or explicitly create a first map"
        )
    sessions.closed(db, fresh=mode in ("new", COMMISSIONING_MODE))
    if mode not in ("new", COMMISSIONING_MODE):
        with sessions.reader(db):
            pass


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


def invalidate(root, reason, token, mode=None):
    bad = dict(
        mode=mode,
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


def validate(cfg, mode=DEFAULT_MODE):
    if mode == COMMISSIONING_MODE:
        if (
            cfg.get("source") != "rtabmap"
            or cfg.get("adapter") != "native"
            or not re.fullmatch("[0-9]+", str(cfg.get("camera_serial", "")))
            or not isinstance(cfg.get("camera_serial"), str)
            or not re.fullmatch("[A-Za-z0-9][A-Za-z0-9_-]{0,63}", str(cfg.get("map_id", "")))
            or not isinstance(cfg.get("map_id"), str)
            or cfg.get("verified") is not False
            or not isinstance(cfg.get("sweep"), dict)
            or cfg["sweep"].get("verified") is not False
        ):
            raise ValueError("commissioning requires unverified native RTAB-Map and a configured camera/map ID")
        # Camera-centred x-forward/y-left/z-up coordinates, not a body
        # calibration. Do not invent an error bound, geometry or floor model.
        return [str(x) for x in (0, 0, 1, 0, -1, 0, 0, 0, 0, -1, 0, 0)]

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


class CommissioningTracker:
    """Fresh camera-relative observations only; never a navigation pose."""
    def __init__(self, cfg, token):
        self.cfg, self.token = cfg, token
        self.last = None

    def snapshot(self, packet, now):
        token, camera, n, stamp, grid, fix, res, x, y, w, h, pose, odom, cells = parse(packet)
        if (
            token != self.token
            or not 0 <= now - stamp <= 0.5
            or not 0 <= stamp - grid <= 1
            or not 0 <= stamp - fix <= 2
            or not 0 < res <= 1
        ):
            raise ValueError("stale or mismatched commissioning tracking")
        if self.last and (
            camera != self.last[0] or n <= self.last[1]
            or not 0 < stamp - self.last[2] <= 0.75
        ):
            raise ValueError("camera changed or tracking gap")
        self.last = camera, n, stamp
        # No tracking_ok=True, map_id, base pose or clearance is published.
        return dict(
            mode=COMMISSIONING_MODE, name=self.cfg["map_id"],
            coordinate_frame="camera_reference", native_session=token,
            camera_session=camera, sequence=n, timestamp=stamp,
            camera_tracking=True, tracking=True, tracking_ok=False,
            verified=False, localization_valid=False, execution_allowed=False,
            observed_grid_cells=int(np.count_nonzero(cells != -1)),
        )


def monitor(proc, directory, root, cfg, token, mode, stopping=lambda: False, *, stationary_epoch=None):
    commissioning = mode == COMMISSIONING_MODE
    if commissioning and (
        not isinstance(stationary_epoch, tuple) or len(stationary_epoch) != 2
        or not isinstance(stationary_epoch[0], str) or not stationary_epoch[0]
        or type(stationary_epoch[1]) is not bool
    ):
        raise ValueError("missing stationary commissioning admission")
    tracker = CommissioningTracker(cfg, token) if commissioning else Tracker(cfg, token, mode)
    last_guard = 0.0
    last_scan = last_track = None
    scan_version = None
    started = time.monotonic()
    active = directory / "capture.enabled"
    session = None
    while proc.poll() is None:
        if not active.exists() or active.read_text().strip() != token:
            return False
        stop_requested = stopping() or (directory / ("stop." + token)).exists()
        if commissioning and (stop_requested or time.monotonic() - last_guard >= 0.25):
            require_commissioning_stationary(cfg, stationary_epoch, root)
            last_guard = time.monotonic()
        if stop_requested:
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
                if not commissioning:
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
                    if commissioning:
                        pose = tracker.snapshot(packet, time.time())
                        pose["obstacle_tripped_at_start"] = stationary_epoch[1]
                    else:
                        data, pose = tracker.snapshot(packet, time.time())
                    if pose["camera_session"] != session or read_config() != cfg:
                        raise ValueError("changed camera calibration or session")
                    if commissioning:
                        publish(root / "mapping_status.json", pose)
                    else:
                        publish_pair(root, data, pose)
                    last_track = frame
        if tracker.last and now - tracker.last[2] > 0.5:
            raise ValueError("no fresh tracking")
        if not last_track and time.monotonic() - started > 60:
            raise ValueError("no synchronized frame or localization match within 60s")
    raise RuntimeError(f"worker exited with status {proc.returncode}")


def run(
    worker, db, mode=DEFAULT_MODE, stopping=lambda: False, token=None, *, mapping_confirmed=False, drives_isolated=False
):
    cfg = read_config()
    matrix = validate(cfg, mode)
    commissioning = mode == COMMISSIONING_MODE
    db = Path(db)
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
        invalidate(root, "preparing database", token, mode)
        reason = "stopped by operator"
        try:
            check_request(cfg, db, mode, mapping_confirmed, drives_isolated=drives_isolated)
            stationary_epoch = None
            if commissioning:
                stationary_epoch = read_commissioning_epoch(cfg)
                require_commissioning_stationary(cfg, stationary_epoch, root)
                db.parent.mkdir(parents=True, exist_ok=True, mode=0o700)
                receipt = dict(
                    commissioning_database=str(db), coordinate_frame="camera_reference",
                    obstacle_tripped_at_start=stationary_epoch[1],
                )
            with ExitStack() as stack:
                if mode == DEFAULT_MODE:
                    clone = (
                        Path(stack.enter_context(tempfile.TemporaryDirectory())) / "localization.db"
                    )
                    copy_db(db, clone)
                    db = clone
                elif mode == "extend":
                    db, receipt = stack.enter_context(sessions.extension(db))
                elif mode in ("new", COMMISSIONING_MODE):
                    db, creation_receipt = stack.enter_context(sessions.creation(db))
                    creation_receipt.update(receipt)
                    receipt = creation_receipt
                if stopping() or read_config() != cfg:
                    raise ValueError("cancelled or changed configuration")
                with marker.open("x") as f:
                    f.write(token)
                proc = None
                try:
                    invalidate(root, "waiting for tracking", token, mode)
                    proc = subprocess.Popen(
                        [worker, directory, db, "new" if commissioning else mode, token, cfg["camera_serial"], *matrix],
                        start_new_session=True,
                    )
                    clean = monitor(
                        proc, directory, root, cfg, token, mode, stopping,
                        **({"stationary_epoch": stationary_epoch} if commissioning else {}),
                    )
                finally:
                    try:
                        if marker.exists() and marker.read_text().strip() == token:
                            marker.unlink()
                        (directory / ("stop." + token)).unlink(missing_ok=True)
                        invalidate(root, "closing database", token, mode)
                    finally:
                        if proc is not None:
                            if proc.poll() is None:
                                proc.terminate()
                            code = proc.wait()
                if code:
                    raise RuntimeError(f"worker failed on close ({code})")
                if commissioning:
                    require_commissioning_stationary(cfg, stationary_epoch, root)
                if mode in RECORD_MODES and (not clean or read_config() != cfg):
                    raise ValueError("mapping discarded without fresh tracking and clean stop")
        except BaseException as exc:
            reason = str(exc) or "interrupted"
            raise
        finally:
            invalidate(root, reason, token, mode)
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
                    localization_valid=False,
                    tracking_ok=False,
                ),
            )
    return receipt


def arguments(argv=None):
    p = argparse.ArgumentParser(description="Localize on the configured saved map by default.")
    p.add_argument(
        "session",
        nargs="*",
        metavar="MODE_OR_DATABASE",
        help="[localize] [PATH.db] or (new|extend|commissioning) PATH.db --confirm-mapping",
    )
    p.add_argument(
        "--confirm-mapping",
        action="store_true",
        help="Authorize this one explicit recording request",
    )
    p.add_argument("--drives-isolated", action="store_true", help="Confirm physical actuator isolation and arm secured for stationary commissioning only")
    p.add_argument("--worker", type=Path, default=Path("build/mapping/pl_rgbd_worker"))
    p.add_argument("--park-confirmed", action="store_true", required=True)
    p.add_argument("--native-session")
    args = p.parse_args(argv)
    parts = args.session
    args.mode = DEFAULT_MODE
    if parts and parts[0] in (DEFAULT_MODE, *RECORD_MODES):
        args.mode = parts.pop(0)
    if len(parts) > 1 or (parts and not parts[0].endswith(".db")):
        p.error("expected [localize|new|extend|commissioning] [PATH.db]")
    if args.mode in RECORD_MODES and (not args.confirm_mapping or not parts):
        p.error("recording requires PATH.db and --confirm-mapping")
    if args.drives_isolated != (args.mode == COMMISSIONING_MODE):
        p.error("commissioning requires --drives-isolated; other modes do not accept it")
    if args.mode == DEFAULT_MODE and args.confirm_mapping:
        p.error("specify new, extend or commissioning to authorize mapping")
    args.database = (
        Path(parts[0])
        if parts
        else sessions.database(runtime() / "rtabmap", read_config()["map_id"])
    )
    return args


def main():
    args = arguments()
    stopped = False

    def stop(signum, _frame):
        nonlocal stopped
        if signum == signal.SIGTERM:
            raise SystemExit("terminated")
        stopped = True

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    result = run(
        args.worker.resolve(),
        args.database,
        args.mode,
        lambda: stopped,
        args.native_session,
        mapping_confirmed=args.confirm_mapping,
        drives_isolated=args.drives_isolated,
    )
    if result:
        print(json.dumps(result))


if __name__ == "__main__":
    main()
