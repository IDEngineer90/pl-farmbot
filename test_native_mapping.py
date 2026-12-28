"""Native protocol and mapping gates. No RTAB installation or motors needed."""

from pathlib import Path
import json
import os
import shutil
import sqlite3
import subprocess
import tempfile
import time
import unittest
from types import SimpleNamespace as NS
from unittest.mock import patch

import numpy as np
import robot_navigation as nav
from mapping import live, clearance, rgbd
from mapping.frame_feed import FrameFeed, native_clear
from localization_producer import publish
from test_task_tools import ops, register

SID = "a" * 32
TOKEN = "b" * 32
SERIAL = "123456"
INTR = (400.0, 400.0, 320.0, 240.0, 0.001)


def config():
    return dict(
        source="rtabmap",
        adapter="native",
        map_id="warehouse",
        verified=False,
        camera_serial=SERIAL,
        frame="map",
        base_frame="base_link",
        position_error_m=0.05,
        R_body_camera=[[0, 0, 1], [-1, 0, 0], [0, -1, 0]],
        t_body_camera_m=[0, 0, 0.3],
        sweep=dict(
            verified=False,
            front_m=0.7,
            rear_m=0.4,
            half_width_m=0.15,
            height_m=0.42,
            margin_m=0.2,
            floor_tolerance_m=0.02,
        ),
    )


def pair():
    k = NS(fx=400.0, fy=400.0, ppx=320.0, ppy=240.0, width=640, height=480, coeffs=[0] * 5)
    p = NS(
        intrinsics=k,
        get_extrinsics_to=lambda _: NS(rotation=np.eye(3).ravel(), translation=[0] * 3),
    )

    def make(data):
        return NS(
            get_data=lambda: data,
            get_frame_number=lambda: 7,
            get_units=lambda: 0.001,
            get_timestamp=lambda: 500.0,
            get_frame_timestamp_domain=lambda: 1,
            profile=NS(as_video_stream_profile=lambda: p),
        )

    return make(np.full((480, 640), 1000, np.uint16)), make(np.full((480, 640), 127, np.uint8))


def packet(seq=1, stamp=100, x=0, raw_x=0, fix=None, token=TOKEN, session=SID):
    header = [
        "PLMAP1",
        token,
        session,
        seq,
        stamp,
        stamp,
        stamp if fix is None else fix,
        0.1,
        -1,
        -1,
        3,
        2,
        x,
        0,
        0,
        0,
        0,
        0,
        raw_x,
        0,
        0,
        0,
        0,
        0,
    ]
    return (" ".join(map(str, header)) + "\n").encode() + bytes([255, 0, 100, 0, 0, 0])


def floor_scene():
    # Exact flat floor viewed from 30 cm, otherwise a far background.
    depth = np.full((480, 640), 3000, np.uint16)
    depth[281:] = np.rint(120000 / np.arange(41, 240)).astype(np.uint16)[:, None]
    return depth


class NativeTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.cfg = config()

    def test_intrinsics_skew_and_shape(self):
        self.assertEqual(len(live.validate(self.cfg)), 12)
        d, i = pair()
        i.get_timestamp = lambda: 512.0
        with self.assertRaises(ValueError):
            rgbd.encode(d, i, SID, TOKEN, 1, 100, SERIAL)
        self.cfg["R_body_camera"][1][0] = 1
        with self.assertRaises(ValueError):
            live.validate(self.cfg)

    def test_atomic_feed(self):
        marker = self.root / "capture.enabled"
        marker.write_text(TOKEN)
        feed = FrameFeed(self.root, None, SERIAL)
        feed.offer(*pair())
        path = self.root / "rgbd.bin"
        for _ in range(100):
            if path.exists():
                break
            time.sleep(0.01)
        key, token, n, stamp, serial, intr, depth = rgbd.unpack(path.read_bytes())
        self.assertEqual((key, token, n, serial, intr), (feed.session, TOKEN, 1, SERIAL, INTR))
        self.assertTrue((depth == 1000).all())
        self.assertFalse((self.root / "frame.bin").exists())

    @unittest.skipUnless(shutil.which("g++"), "C++17 compiler needed")
    def test_real_cpp_reader(self):
        source = """#include "mapping/pair.hpp"
#include <iostream>
int main(){
    Pair p;
    try { p.read(std::cin); } catch(...) { return 2; }
    return p.depth.at(600)==1000 && p.ir.at(600)==127 && p.seq==1 && p.scale==.001 ? 0:1;
}
"""
        binary = self.root / "read"
        subprocess.run(
            [
                "g++",
                "-std=c++17",
                "-Wall",
                "-Wextra",
                "-Werror",
                "-I",
                str(Path(__file__).resolve().parent),
                "-x",
                "c++",
                "-",
                "-o",
                binary,
            ],
            input=source.encode(),
            check=True,
        )
        body = rgbd.encode(*pair(), SID, TOKEN, 1, 100, SERIAL)
        for data, code in [
            (body, 0),
            (body[:-2], 2),
            (body + b"x", 2),
            (body.replace(b"PLRGBD1", b"BAD"), 2),
        ]:
            self.assertEqual(subprocess.run([binary], input=data).returncode, code)

    def test_graph_correction_does_not_add_travel(self):
        tracker = live.Tracker(self.cfg, TOKEN, "new")
        data, loc = tracker.snapshot(packet(), 100)
        self.assertFalse(loc["verified"])
        self.assertEqual(data["cells"], [[-1, 0, 1], [0, 0, 0]])
        _, loc = tracker.snapshot(packet(2, 100.1, 0.09, 0.05), 100.2)
        self.assertAlmostEqual(loc["distance_travelled_m"], 0.05)
        self.assertAlmostEqual(loc["x_m"], 0.09)
        with self.assertRaisesRegex(ValueError, "discontinuity"):
            tracker.snapshot(packet(3, 100.2, 1, 0.06), 100.3)

    def test_invalid_tracking(self):
        for bad in (
            packet(2, 100.1, session="f" * 32),
            packet(2, 100.1, fix=0),
            packet(2, 100.1, token=SID),
            packet(2, 100.1)[:-1],
            packet(),
            packet(2, 100.1, x=float("nan")),
            packet(2, 100.1)[:-1] + b"z",
        ):
            t = live.Tracker(self.cfg, TOKEN, "localize")
            t.snapshot(packet(), 100)
            with self.assertRaises(ValueError):
                t.snapshot(bad, 100.2)

    def test_mixed_map_and_pose(self):
        self.cfg["verified"] = True
        data, loc = live.Tracker(self.cfg, TOKEN, "new").snapshot(packet(), 100)
        cfg = dict(verified=True, footprint_radius_m=0.3, max_pose_error_m=0.1)
        nav.checked_pose(loc, data, cfg, 100)
        with self.assertRaises(ValueError):
            nav.checked_pose(dict(loc, sequence=7), data, cfg, 100)

    def test_floor_and_blind_spots(self):
        scene = floor_scene()
        status = clearance.assess(scene, INTR, self.cfg)
        self.assertEqual(status, {"F": "clear", "L": "unknown", "R": "unknown"})
        scene[365:380, 300:350] = 0
        self.assertEqual(clearance.assess(scene, INTR, self.cfg)["F"], "unknown")
        for row in [120, 370, 445]:
            raw = floor_scene()
            raw[row, 320] = 800
            self.assertEqual(clearance.assess(raw, INTR, self.cfg)["F"], "blocked")

    def test_native_veto(self):
        now = time.time()
        feed = NS(rgbd_serial=SERIAL, session=SID, directory=self.root)
        (self.root / "capture.enabled").write_text(TOKEN)
        ticket = dict(code="F", native_session=TOKEN)
        status = dict(
            native_session=TOKEN, camera_session=SID, timestamp=now, tracking_ok=True, verified=True
        )
        publish(self.root / "mapping_status.json", status)
        for changes, expected in [
            ({}, True),
            ({"timestamp": now - 1}, False),
            ({"camera_session": TOKEN}, False),
            ({"states": {"F": "blocked"}}, False),
        ]:
            sweep = dict(status, states={"F": "clear"})
            sweep.update(changes)
            publish(self.root / "depth_sweep.json", sweep)
            self.assertEqual(native_clear(ticket, feed, self.root), expected)
        self.assertFalse(native_clear(dict(ticket, native_session="other"), feed, self.root))
        self.assertTrue(native_clear({"code": "S"}, None, self.root))

    def test_real_supervisor_loop(self):
        token_file = self.root / "capture.enabled"
        token_file.write_text(TOKEN)
        stamp = time.time()
        (self.root / "rgbd.bin").write_bytes(rgbd.encode(*pair(), SID, TOKEN, 1, stamp, SERIAL))
        (self.root / "tracking.bin").write_bytes(packet(stamp=stamp))

        class Process:
            def poll(proc):
                if (self.root / "mapping_status.json").exists():
                    token_file.unlink()

        with patch.object(live, "read_config", return_value=self.cfg):
            live.monitor(Process(), self.root, self.root, self.cfg, TOKEN, "new")
        info = ops.read(self.root / "mapping_status.json")
        self.assertEqual(info["sequence"], 1)
        self.assertFalse(info["execution_allowed"])
        self.assertEqual(info["timestamp"], ops.read(self.root / "local_map.json")["timestamp"])
        live.invalidate(self.root, "lost", TOKEN)
        self.assertFalse(ops.read(self.root / "localization.json")["tracking_ok"])

    def test_db_source_never_modified(self):
        a, b = self.root / "a.db", self.root / "b.db"
        with sqlite3.connect(a) as db:
            for name in ["Node", "Admin", "Data"]:
                db.execute("create table " + name + "(id int)")
            db.execute("insert into Node values(1)")
        before = a.read_bytes()
        live.copy_db(a, b)
        b.write_bytes(b"changed")
        self.assertEqual(a.read_bytes(), before)
        with self.assertRaises(ValueError):
            live.copy_db(a, b)

    def test_manifest_and_unavailable_status(self):
        handlers = {}
        register(NS(register_tool=lambda **kw: handlers.update({kw["name"]: kw["handler"]})))
        manifest = (Path(__file__).parent / "hermes_plugin/rover_control/plugin.yaml").read_text()
        for name in ("robot_mapping_status", "robot_start_exploration", "robot_return_home"):
            self.assertIn("  - " + name + "\n", manifest)
            self.assertTrue(callable(handlers[name]))
        with patch.object(ops, "ROOT", self.root):
            self.assertFalse(json.loads(handlers["robot_mapping_status"]({}))["verified"])
            self.assertIn("error", json.loads(handlers["robot_start_exploration"]({"range_m": -1})))

    def test_native_tickets_cannot_run_on_legacy_bridge(self):
        import threading
        from phase4_bridge import MotionWindow

        trace = []
        m = MotionWindow(threading.RLock(), lambda reason: trace.append("stop"), trace.append)
        self.addCleanup(m.invalidate)
        with patch.dict(os.environ, ROVER_RUNTIME_DIR=str(self.root), ROVER_PHASE4_LIVE="1"):
            for gate in [None, lambda doc: False, lambda doc: True]:
                publish(
                    self.root / "motion_ticket.json",
                    dict(
                        ticket="abc",
                        code="F",
                        native_session=TOKEN,
                        issued=time.monotonic(),
                        epoch=m.epoch,
                        run_id="test",
                    ),
                )
                with m.lock:
                    if gate is None or len(trace) < 2:
                        with self.assertRaises(ValueError):
                            m.step("abc", lambda: True, gate)
                    else:
                        m.step("abc", lambda: True, gate)
        self.assertEqual(trace, ["stop", "stop", "F"])
        self.assertEqual(m.active_native["native_session"], TOKEN)
        m.invalidate()
        self.assertIsNone(m.active_native)

    def test_guard_requires_reviewed_geometry(self):
        env = dict(stopping_margin_m=0.1, drive_speed_mps=0.15)
        nav_cfg = dict(footprint_radius_m=0.8)
        with self.assertRaises(ValueError):
            clearance.guard_config(self.cfg, env, nav_cfg)
        self.cfg["sweep"]["verified"] = True
        clearance.guard_config(self.cfg, env, nav_cfg)
        with self.assertRaises(ValueError):
            clearance.guard_config(self.cfg, env, dict(footprint_radius_m=0.6))
