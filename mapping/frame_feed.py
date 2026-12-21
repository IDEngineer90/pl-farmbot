"""Depth-only feed from the existing PL-owned RealSense pipeline."""
import os
import queue
import threading
import time
import uuid
from pathlib import Path

import numpy as np


def runtime_dir():
    return Path(os.environ.get("ROVER_MAPPING_RUNTIME", f"/dev/shm/pl-farmbot-mapping-{os.getuid()}"))


def encode_scan(session, sequence, stamp, xyz):
    """RealSense optical XYZ (right, down, forward), metres -> binary scan."""
    xyz = np.asarray(xyz, dtype=np.float32).reshape(-1, 3)
    # RTAB-Map local convention: x forward, y left, z up.
    xyz = xyz[np.isfinite(xyz).all(axis=1) & (xyz[:, 2] >= 0.25) &
              (xyz[:, 2] <= 4.0)]
    if len(xyz) < 100 or len(xyz) > 30000:
        raise ValueError("insufficient or excessive valid scan points")
    points = np.ascontiguousarray(xyz[:, [2, 0, 1]] * [1, -1, -1], dtype="<f4")
    header = f"PLSCAN1 {session} {sequence} {stamp:.9f} {len(points)}\n"
    return header.encode("ascii") + points.tobytes()


def encode_ir(session, sequence, stamp, image):
    """RealSense Y8 infrared image -> binary frame, written alongside the
    depth scan of the SAME sequence number (see encode_scan) so a future
    consumer (mapping/worker.cpp - not yet reading this) can pair them for
    infrared-assisted visual odometry. A separate file/wire format from
    frame.bin/PLSCAN1 on purpose, so today's depth-only worker keeps
    working unchanged - it never looks for this file."""
    image = np.asarray(image)
    if image.dtype != np.uint8 or image.ndim != 2:
        raise ValueError("infrared image must be a 2D uint8 (Y8) array")
    height, width = image.shape
    if width < 1 or height < 1:
        raise ValueError("infrared image must be non-empty")
    header = f"PLIR1 {session} {sequence} {stamp:.9f} {width} {height}\n"
    return header.encode("ascii") + np.ascontiguousarray(image).tobytes()


class FrameFeed:
    def __init__(self, directory, rs):
        self.directory = Path(directory)
        self.directory.mkdir(mode=0o700, parents=True, exist_ok=True)
        self.rs = rs
        self.q = queue.Queue(maxsize=1)
        self.last = 0.0
        self.sequence = 0
        self.session = uuid.uuid4().hex
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def invalidate(self):
        # Changing camera mode for manipulation invalidates the mapping reference.
        self.session = uuid.uuid4().hex

    def offer(self, depth, infrared=None):
        now = time.monotonic()
        if now - self.last < 0.2:
            return
        self.last = now
        try:
            self.q.put_nowait((depth, infrared, time.time(), self.session))
        except queue.Full:
            pass

    def _run(self):
        pc = self.rs.pointcloud()
        token = None
        last_frame = None
        while True:
            depth, infrared, stamp, session = self.q.get()
            try:
                marker = self.directory / "capture.enabled"
                if not marker.exists() or session != self.session or time.time()-stamp > 0.5:
                    continue
                current = marker.read_text().strip()
                if current != token:
                    token, last_frame = current, None
                frame_id = depth.get_frame_number()
                if frame_id == last_frame:
                    continue
                last_frame = frame_id
                # SDK uses the calibrated depth intrinsics/distortion.
                points = pc.calculate(depth)
                intr = depth.profile.as_video_stream_profile().intrinsics
                raw = np.asanyarray(points.get_vertices()).view(np.float32)
                xyz = raw.reshape(intr.height, intr.width, 3)[::4, ::4]
                self.sequence += 1
                payload = encode_scan(session, self.sequence, stamp, xyz)
                # Same sequence number as the depth scan above, so a future
                # consumer can pair them - encoded even if it fails to
                # write below, since that failure must not drop the depth
                # scan this process already committed to publishing.
                ir_payload = None
                if infrared is not None:
                    try:
                        ir_payload = encode_ir(
                            session, self.sequence, stamp,
                            np.asanyarray(infrared.get_data()),
                        )
                    except ValueError:
                        ir_payload = None
                if time.time()-stamp > 0.5 or session != self.session or marker.read_text().strip() != token:
                    continue
                tmp = self.directory / ("scan." + session + ".tmp")
                tmp.write_bytes(payload)
                os.replace(tmp, self.directory / "frame.bin")
                if ir_payload is not None:
                    ir_tmp = self.directory / ("ir." + session + ".tmp")
                    ir_tmp.write_bytes(ir_payload)
                    os.replace(ir_tmp, self.directory / "ir.bin")
            except (FileNotFoundError, ValueError):
                continue
            except Exception as e:
                print(f">> [mapping] dropped depth frame: {e}")
                time.sleep(0.5)
