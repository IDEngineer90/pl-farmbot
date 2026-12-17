"""Opt-in, one-slot RGB-D feed from PL's existing fixed camera. No camera ownership."""
import os
import queue
import threading
import time
import uuid
from pathlib import Path

import numpy as np


def encode_frame(session, sequence, stamp, bgr, depth_m, intrinsics):
    h, w = bgr.shape[:2]
    if bgr.shape != (h, w, 3) or bgr.dtype != np.uint8 or depth_m.shape != (h, w):
        raise ValueError("RGB-D shape/type mismatch")
    if not (0 < w <= 640 and 0 < h <= 480):
        raise ValueError("unsupported frame size")
    fx, fy, cx, cy = map(float, intrinsics)
    if not np.isfinite([fx, fy, cx, cy, stamp]).all() or min(fx, fy) <= 0:
        raise ValueError("invalid camera intrinsics")
    depth = np.array(depth_m, dtype="<f4", order="C", copy=True)
    depth[~np.isfinite(depth) | (depth <= 0)] = 0
    header = f"PLRGBD1 {session} {sequence} {stamp:.9f} {w} {h} {fx} {fy} {cx} {cy}\n"
    return header.encode("ascii") + np.ascontiguousarray(bgr).tobytes() + depth.tobytes()


class FrameFeed:
    def __init__(self, directory, rs, scale):
        self.directory = Path(directory)
        self.directory.mkdir(mode=0o700, parents=True, exist_ok=True)
        self.session = uuid.uuid4().hex
        self.rs = rs
        self.scale = scale
        self.q = queue.Queue(maxsize=1)
        self.last = 0.0
        self.sequence = 0
        self.dropped = 0
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def offer(self, frames):
        # Do not align, encode, write, wait or open a camera on the safety thread.
        now = time.monotonic()
        if now - self.last < 0.2:
            return
        self.last = now
        try:
            self.q.put_nowait((frames, time.time()))
        except queue.Full:
            self.dropped += 1

    def _run(self):
        align = self.rs.align(self.rs.stream.color)
        import cv2
        rectification = None
        while True:
            frames, stamp = self.q.get()
            try:
                if time.time() - stamp > 0.5:
                    continue
                aligned = align.process(frames)
                color = aligned.get_color_frame()
                depth = aligned.get_depth_frame()
                if not color or not depth:
                    continue
                intr = color.profile.as_video_stream_profile().intrinsics
                bgr = np.asanyarray(color.get_data())
                z = np.asanyarray(depth.get_data()).astype(np.float32) * self.scale
                K = np.array([[intr.fx, 0, intr.ppx], [0, intr.fy, intr.ppy], [0, 0, 1]], dtype=np.float64)
                if intr.model != self.rs.distortion.none:
                    if intr.model != self.rs.distortion.brown_conrady:
                        raise ValueError("unsupported color distortion; rectify/calibrate before mapping")
                    key = (intr.width, intr.height, intr.fx, intr.fy, intr.ppx, intr.ppy, tuple(intr.coeffs))
                    if rectification is None or rectification[0] != key:
                        maps = cv2.initUndistortRectifyMap(K, np.array(intr.coeffs), None, K,
                            (intr.width, intr.height), cv2.CV_32FC1)
                        rectification = (key, maps)
                    mx, my = rectification[1]
                    bgr = cv2.remap(bgr, mx, my, cv2.INTER_LINEAR)
                    z = cv2.remap(z, mx, my, cv2.INTER_NEAREST)
                self.sequence += 1
                payload = encode_frame(self.session, self.sequence, stamp, bgr, z,
                                       (intr.fx, intr.fy, intr.ppx, intr.ppy))
                if time.time() - stamp > 0.5:
                    continue
                tmp = self.directory / ("frame." + self.session + ".tmp")
                tmp.write_bytes(payload)
                os.replace(tmp, self.directory / "frame.bin")
            except Exception as e:
                # Mapping must not break the original depth/safety loop.
                print(f">> [mapping] dropped RGB-D frame: {e}")
                time.sleep(1)
