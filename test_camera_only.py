"""No Pi, serial devices, RTAB-Map installation or real cameras required."""

from contextlib import redirect_stdout
import io
import json
import os
from pathlib import Path
import runpy
import socket
import sys
import tempfile
import time
from types import SimpleNamespace as NS
import unittest
from unittest.mock import MagicMock, Mock, patch

import numpy as np

from mapping import camera_only as camera, rgbd
from mapping.frame_feed import FrameFeed

SERIAL = "123456789"
PROJECT = Path(__file__).resolve().parent


def pair(n=1, mm=1000, skew=1):
    intr = NS(fx=400, fy=400, ppx=320, ppy=240, width=640, height=480, coeffs=[0] * 5)
    profile = NS(
        intrinsics=intr,
        get_extrinsics_to=lambda _: NS(rotation=np.eye(3).ravel(), translation=[0] * 3),
    )

    def make(data, ts):
        return NS(
            get_data=lambda: data,
            get_frame_number=lambda: n,
            get_timestamp=lambda: ts,
            get_frame_timestamp_domain=lambda: 1,
            get_units=lambda: 0.001,
            profile=NS(as_video_stream_profile=lambda: profile),
        )

    return make(np.full((480, 640), mm, np.uint16), n * 33), make(
        np.ones((480, 640), np.uint8), n * 33 + skew
    )


class CameraTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.enterContext(
            patch.dict(
                os.environ,
                dict(
                    ROVER_PROJECT_DIR=str(self.root),
                    ROVER_MAPPING_RUNTIME=str(self.root / "feed"),
                    ROVER_RTAB_RGBD="1",
                    ROVER_RUNTIME_DIR=str(self.root / "runtime"),
                    ARDUINO_MOCK="1",
                ),
            )
        )
        for key in (
            "ROVER_PHASE4_LIVE",
            "ROVER_GNSS_VO",
            "ROVER_RTAB_FEED",
            "ROVER_CAMERA_SERIAL",
            "ROVER_CAMERA_ONLY",
        ):
            os.environ.pop(key, None)
        self.feed = Mock(session="a" * 32, rgbd_serial=SERIAL, error=None)
        self.bench = camera.Bench(self.feed, self.root)

    def test_status_clear_blocked_and_stale(self):
        status = {"cmd": "get_status"}
        clearance = {"cmd": "check_clearance"}
        self.assertFalse(self.bench.query(status)["fresh"])
        for n, mm, state in ((1, 1000, "clear"), (2, 350, "blocked"), (3, 0, "unknown")):
            self.bench.accept(*pair(n, mm), time.time())
            result = self.bench.query(clearance)
            self.assertEqual(result["state"], state)
            self.assertFalse(result["movement_authorized"])
            self.assertEqual(result["sequence"], n)
        reply = self.bench.query(status)
        self.assertEqual(reply["mode"], "CAMERA_ONLY")
        self.assertFalse(reply["phase4_live"])
        self.assertIsNone(reply["last_cmd"])
        self.assertEqual(reply["skew_ms"], 1)
        with patch.object(camera.time, "time", return_value=time.time() + 1):
            self.assertFalse(self.bench.query(status)["fresh"])
            self.assertEqual(self.bench.query(clearance)["state"], "unknown")

    def test_same_pair_reaches_shared_native_reader_only_after_request(self):
        feed = FrameFeed(self.root, None, SERIAL)
        bench = camera.Bench(feed, self.root)
        bench.accept(*pair(), time.time())
        self.assertFalse((self.root / "capture.enabled").exists())
        time.sleep(0.05)
        path = self.root / "rgbd.bin"
        self.assertFalse(path.exists())
        (self.root / "capture.enabled").write_text("c" * 32)
        time.sleep(0.03)
        bench.accept(*pair(2, 320), time.time())
        end = time.monotonic() + 2
        while not path.exists() and time.monotonic() < end:
            time.sleep(0.01)
        session, token, _, stamp, serial, intr, depth = rgbd.unpack(path.read_bytes())
        self.assertEqual((session, token, serial), (feed.session, "c" * 32, SERIAL))
        clearance = bench.query({"cmd": "check_clearance"})
        self.assertEqual(stamp, clearance["frame_timestamp"])
        self.assertAlmostEqual(
            float(depth[240, 320]) * intr[-1], clearance["zones"]["center"]["distance_m"]
        )

    def test_invalid_or_replayed_frames_rejected(self):
        self.bench.accept(*pair(), time.time())
        for data, ts in [
            (pair(), time.time()),
            (pair(2, skew=6), time.time()),
            (pair(3), time.time() - 2),
            ((None, None), time.time()),
        ]:
            with self.assertRaises(ValueError):
                self.bench.accept(*data, ts)
        self.feed.offer.assert_called_once()

    def test_scan_hold_blocks_export(self):
        (self.root / "arm_scan_hold.json").touch()
        self.bench.accept(*pair(), time.time())
        self.feed.offer.assert_not_called()

    def test_read_only_http(self):
        def post(doc):
            payload = json.dumps(doc).encode()
            header = b"POST /command HTTP/1.0\r\nContent-Length: %d\r\n\r\n" % len(payload)
            client, server = socket.socketpair()
            with client, server:
                client.settimeout(2)
                client.sendall(header + payload)
                camera.Handler(server, ("127.0.0.1", 1), NS(bench=self.bench))
                server.shutdown(socket.SHUT_WR)
                with client.makefile("rb") as stream:
                    response, body = stream.read().split(b"\r\n\r\n", 1)
                return int(response.split()[1]), json.loads(body)

        for cmd in (
            "drive",
            "stop",
            "drive_timed",
            "phase4_step",
            "enter_maintenance",
            "third_motor",
            "metric_move",
            "arm_initialize",
            "mission_start",
            "capture_image",
        ):
            code, body = post({"cmd": cmd})
            self.assertEqual(code, 400)
            self.assertEqual(body["msg"], "error")
        for cmd in ("get_status", "check_clearance"):
            code, body = post({"cmd": cmd})
            self.assertEqual(code, 200)
            self.assertFalse(body["movement_authorized"])
        for limit in (True, -1, 0, 7, float("nan")):
            self.assertEqual(post({"cmd": "check_clearance", "clearance_m": limit})[0], 400)

    def test_conflicting_modes_never_launch(self):
        for name in ("ROVER_PHASE4_LIVE", "ROVER_GNSS_VO", "ROVER_RTAB_FEED"):
            with patch.dict(os.environ, {name: "1"}), redirect_stdout(io.StringIO()), patch.object(
                camera, "capture"
            ) as start:
                self.assertEqual(camera.main(), 1)
                start.assert_not_called()

    def test_serial_selection(self):
        rs = MagicMock()
        rs.context().query_devices.return_value = []
        with self.assertRaises(ValueError):
            camera.choose_camera(rs)
        rs.context().query_devices.return_value = [
            NS(get_info=lambda _: "3601"),
            NS(get_info=lambda _: SERIAL),
        ]
        with self.assertRaises(ValueError):
            camera.choose_camera(rs)
        os.environ["ROVER_CAMERA_SERIAL"] = SERIAL
        self.assertEqual(camera.choose_camera(rs), SERIAL)

    def test_real_entrypoint_fake_camera_no_controller_imports(self):
        rs = MagicMock()
        device = rs.pipeline.return_value.start.return_value.get_device.return_value
        device.get_info.return_value = SERIAL
        rs.context().query_devices.return_value = [device]

        def frame(n, mm, skew):
            d, i = pair(n, mm, skew)
            return NS(get_depth_frame=lambda: d, get_infrared_frame=lambda index: i)

        reports = []
        server = MagicMock()

        def next_frame(timeout):
            if server.bench.count:
                reports.append(server.bench.query({"cmd": "check_clearance"})["state"])
            return next(stream)

        def frames():
            yield frame(1, 1000, 1)
            yield frame(2, 350, 1)
            yield frame(3, 350, 8)
            raise KeyboardInterrupt

        stream = frames()
        rs.pipeline().wait_for_frames.side_effect = next_frame
        modules = {
            k: None
            for k in (
                "serial",
                "serial_ports",
                "planting_sequence",
                "tkinter",
                "battery_monitor",
                "gnss_rtk",
                "phase4_bridge",
            )
        }
        modules["pyrealsense2"] = rs
        with patch.dict(sys.modules, modules), patch.object(
            camera, "ThreadingHTTPServer"
        ) as listener, redirect_stdout(io.StringIO()):
            listener.return_value.__enter__.return_value = server
            with self.assertRaises(SystemExit) as done:
                runpy.run_path(str(PROJECT / "PL3.7.py"), run_name="__main__")
        self.assertEqual(done.exception.code, 0)
        self.assertEqual(reports, ["clear", "blocked", "unknown"])
        rs.pipeline().start.assert_called_once()
        rs.pipeline().stop.assert_called_once()
        server.shutdown.assert_called_once()
        self.assertEqual(rs.config().enable_stream.call_count, 2)
        device.first_depth_sensor().set_option.assert_called_once_with(rs.option.emitter_enabled, 0)

    def test_alias_and_invalid_flag(self):
        for value in ("1", "yes"):
            with patch.dict(os.environ, ARDUINO_MOCK="0", ROVER_CAMERA_ONLY=value), patch.object(
                camera, "main", return_value=0
            ) as main:
                with self.assertRaises(SystemExit):
                    runpy.run_path(str(PROJECT / "PL3.7.py"), run_name="__main__")
                self.assertEqual(main.called, value == "1")


if __name__ == "__main__":
    unittest.main()
