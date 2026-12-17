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

    def offer(self, depth):
        now = time.monotonic()
        if now - self.last < 0.2:
            return
        self.last = now
        try:
            self.q.put_nowait((depth, time.time(), self.session))
        except queue.Full:
            pass

    def _run(self):
        pc = self.rs.pointcloud()
        token = None
        last_frame = None
        while True:
            depth, stamp, session = self.q.get()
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
                if time.time()-stamp > 0.5 or session != self.session or marker.read_text().strip() != token:
                    continue
                tmp = self.directory / ("scan." + session + ".tmp")
                tmp.write_bytes(payload)
                os.replace(tmp, self.directory / "frame.bin")
            except (FileNotFoundError, ValueError):
                continue
            except Exception as e:
                print(f">> [mapping] dropped depth frame: {e}")
                time.sleep(0.5)
