"""D435-only bench. No serial, actuator, mission, GUI or battery imports."""

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
import threading
import time

from platform_clearance import describe_clearance
from . import rgbd
from .frame_feed import FrameFeed, runtime_dir


def choose_camera(rs):
    serials = [d.get_info(rs.camera_info.serial_number) for d in rs.context().query_devices()]
    wanted = os.environ.get("ROVER_CAMERA_SERIAL")
    if wanted and wanted in serials:
        return wanted
    if not wanted and len(serials) == 1:
        return serials[0]
    raise ValueError(f"Set ROVER_CAMERA_SERIAL to one connected camera. Detected {serials}")


class Bench:
    def __init__(self, feed, root):
        self.feed = feed
        self.root = root
        self.serial = feed.rgbd_serial
        self.latest = None
        self.count = 0
        self.last_ids = None
        self.last_error = "waiting for synchronized frames"

    def accept(self, depth, ir, stamp):
        # Validate using the exact worker protocol even before a native session
        # exists. The probe packet stays in memory and never enables capture.
        if not depth or not ir:
            raise ValueError("missing depth or left IR frame")
        ids = depth.get_frame_number(), ir.get_frame_number()
        if self.last_ids and any(n <= old for n, old in zip(ids, self.last_ids)):
            raise ValueError("repeated or reordered camera frame")
        packet = rgbd.encode(
            depth, ir, self.feed.session, "0" * 32, self.count + 1, stamp, self.serial
        )
        _, _, seq, _, _, intr, raw = rgbd.unpack(packet)
        if not 0 <= time.time() - stamp <= 0.25:
            raise ValueError("stale camera frame")
        skew = abs(depth.get_timestamp() - ir.get_timestamp())
        if not (self.root / "arm_scan_hold.json").exists():
            # Only the native supervisor may activate its shared file writer.
            self.feed.offer(depth, ir, stamp)
        self.last_ids = ids
        self.count = seq
        self.last_error = None
        self.latest = (raw, intr[-1], stamp, seq, skew)

    def reject(self, reason):
        self.latest = None
        self.last_error = str(reason)

    def query(self, doc):
        if not isinstance(doc, dict):
            raise ValueError("expected JSON object")
        frame = self.latest
        now = time.time()
        if doc == {"cmd": "get_status"}:
            return dict(
                msg="status",
                mode="CAMERA_ONLY",
                camera_serial=self.serial,
                native_rgbd=True,
                phase4_live=False,
                movement_authorized=False,
                arduino_connected=False,
                last_cmd=None,
                frames=self.count,
                fresh=bool(frame and 0 <= now - frame[2] <= 0.5),
                skew_ms=frame[4] if frame else None,
                frame_error=self.last_error,
                feed_error=self.feed.error,
            )
        if doc.get("cmd") != "check_clearance" or set(doc) - {"cmd", "clearance_m"}:
            raise ValueError("camera-only mode permits get_status and check_clearance only")
        limit = doc.get("clearance_m", 0.60)
        if type(limit) not in (int, float) or not 0.25 <= limit <= 6:
            raise ValueError("clearance_m must be between 0.25 and 6")
        raw, scale, stamp, seq, _ = frame or (None, None, None, None, None)
        return dict(
            describe_clearance(
                raw,
                None,
                scale,
                None,
                frame_ts=stamp,
                now=now,
                max_age_s=0.5,
                expect_right=False,
                band_half=60,
                clearance_m=limit,
            ),
            frame_timestamp=stamp,
            sequence=seq,
        )


class Handler(BaseHTTPRequestHandler):
    timeout = 2

    def reply(self, status, result):
        payload = json.dumps(result, allow_nan=False).encode()
        self.send_response(status)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(payload)))
        self.end_headers()
        self.wfile.write(payload)

    def do_GET(self):
        if self.path == "/health":
            self.reply(200, dict(msg="ok", board="camera_only", movement_authorized=False))
        else:
            self.send_error(404)

    def do_POST(self):
        if self.path != "/command":
            self.send_error(404)
            return
        try:
            length = int(self.headers.get("Content-Length", "0"))
            if not 0 < length <= 1024:
                raise ValueError("expected a short JSON request")
            result = self.server.bench.query(json.loads(self.rfile.read(length)))
        except (ValueError, RecursionError) as exc:
            self.reply(400, dict(msg="error", data=str(exc), movement_authorized=False))
            return
        self.reply(200, result)

    def log_message(self, *args):
        pass


def capture(rs, server):
    serial = choose_camera(rs)
    cfg = rs.config()
    cfg.enable_device(serial)
    cfg.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
    cfg.enable_stream(rs.stream.infrared, 1, 640, 480, rs.format.y8, 30)
    pipe = rs.pipeline()
    profile = pipe.start(cfg)
    try:
        device = profile.get_device()
        if device.get_info(rs.camera_info.serial_number) != serial:
            raise ValueError("unexpected camera serial")
        device.first_depth_sensor().set_option(rs.option.emitter_enabled, 0)
        root = Path(
            os.getenv("ROVER_RUNTIME_DIR")
            or Path(os.getenv("ROVER_PROJECT_DIR", ".")) / ".robot_runtime"
        )
        server.bench = bench = Bench(FrameFeed(runtime_dir(), rs, serial), root)
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        try:
            print(
                f"CAMERA_ONLY {serial} | IR + depth | http://127.0.0.1:8765 | Ctrl+C to exit",
                flush=True,
            )
            last_report = 0
            while True:
                frames = pipe.wait_for_frames(2000)
                try:
                    bench.accept(
                        frames.get_depth_frame(), frames.get_infrared_frame(1), time.time()
                    )
                except ValueError as exc:
                    bench.reject(exc)
                if time.monotonic() - last_report >= 1:
                    last_report = time.monotonic()
                    status = bench.query({"cmd": "get_status"})
                    clearance = bench.query({"cmd": "check_clearance"})
                    print(
                        json.dumps(
                            dict(
                                frames=status["frames"],
                                fresh=status["fresh"],
                                skew_ms=status["skew_ms"],
                                state=clearance["state"],
                                center_m=clearance["zones"]["center"]["distance_m"],
                                error=status["frame_error"] or status["feed_error"],
                            ),
                            allow_nan=False,
                        ),
                        flush=True,
                    )
        finally:
            bench.reject("capture stopped")
            server.shutdown()
            thread.join()
    finally:
        pipe.stop()


def main():
    try:
        for name in ("ROVER_PHASE4_LIVE", "ROVER_GNSS_VO", "ROVER_RTAB_FEED"):
            if os.getenv(name, "0") != "0":
                raise ValueError(f"unset {name} for the camera bench")
        import pyrealsense2 as rs

        with ThreadingHTTPServer(("127.0.0.1", 8765), Handler) as server:
            capture(rs, server)
    except KeyboardInterrupt:
        return 0
    except (ImportError, RuntimeError, ValueError, OSError) as exc:
        print(f"Camera-only startup or capture failed: {exc}", flush=True)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
