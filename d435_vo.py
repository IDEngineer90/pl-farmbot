"""Metric rigid motion of a parked wrist camera. No camera ownership."""

import numpy as np
from vo_motion import rigid_motion_3d, yaw_from_R


def body_delta(R, t, mount, offset):
    # Scene points move oppositely to the camera. Conjugate the inverse
    # by T_body_camera including the wrist lever arm.
    rotation = mount @ R.T @ mount.T
    translation = offset - rotation @ offset - mount @ R.T @ t
    return translation, yaw_from_R(rotation)


class D435Vo:
    def __init__(
        self, intrinsics, depth_scale, cam_to_body_R, cam_to_body_t, min_inliers=12, max_rms_m=0.03
    ):
        self.fx, self.fy, self.cx, self.cy = intrinsics
        self.scale = depth_scale
        self.mount = np.asarray(cam_to_body_R, float)
        self.offset = np.asarray(cam_to_body_t, float)
        if (
            self.mount.shape != (3, 3)
            or self.offset.shape != (3,)
            or not np.isfinite(self.offset).all()
            or not np.allclose(self.mount.T @ self.mount, np.eye(3), atol=1e-5)
            or not np.isclose(np.linalg.det(self.mount), 1)
            or not np.isfinite([*intrinsics, depth_scale]).all()
            or min(self.fx, self.fy, self.scale) <= 0
        ):
            raise ValueError("invalid camera calibration")
        self.minimum = max(12, min_inliers)
        self.rms = max_rms_m
        self.prev = None

    def point(self, uv, depth):
        u, v = uv
        if not (0 <= u < depth.shape[1] and 0 <= v < depth.shape[0]):
            return None
        z = float(depth[int(v), int(u)]) * self.scale
        if not 0.25 <= z <= 4:
            return None
        return np.array([(u - self.cx) * z / self.fx, (v - self.cy) * z / self.fy, z])

    def step(self, gray, depth, ts):
        import cv2

        result = dict(dx=0.0, dy=0.0, dyaw=0.0, tracking_ok=False, ts=ts)
        if gray is None:  # Depth-only stream, use static range edges
            gray = np.clip(depth.astype(float) * self.scale * 60, 0, 255).astype("uint8")
        if gray.shape != depth.shape or gray.ndim != 2:
            raise ValueError("aligned single channel frames required")
        previous = self.prev
        self.prev = (gray.copy(), depth.copy(), ts)
        if previous is None or not 0 < ts - previous[2] <= 0.35:
            return result
        old, old_depth, _ = previous
        pts = cv2.goodFeaturesToTrack(old, 300, 0.01, 8)
        if pts is None or len(pts) < self.minimum:
            return result
        nxt, ok, _ = cv2.calcOpticalFlowPyrLK(old, gray, pts, None)
        if nxt is None:
            return result
        back, valid, _ = cv2.calcOpticalFlowPyrLK(gray, old, nxt, None)
        if back is None:
            return result
        good = (ok.ravel() & valid.ravel()).astype(bool) & (
            np.linalg.norm((back - pts).reshape(-1, 2), axis=1) < 1.0
        )
        pairs = [
            (self.point(a, old_depth), self.point(b, depth))
            for a, b in zip(pts[good].reshape(-1, 2), nxt[good].reshape(-1, 2))
        ]
        pairs = [(a, b) for a, b in pairs if a is not None and b is not None]
        if len(pairs) < self.minimum:
            return result
        p, q = np.asarray(pairs).transpose(1, 0, 2)
        try:
            R, t, _ = rigid_motion_3d(p, q)
            keep = np.linalg.norm(p @ R.T + t - q, axis=1) <= self.rms
            if keep.sum() < max(self.minimum, 0.7 * len(p)):
                return result
            R, t, rms = rigid_motion_3d(p[keep], q[keep])
        except (ValueError, np.linalg.LinAlgError):
            return result
        delta, yaw = body_delta(R, t, self.mount, self.offset)
        dt = ts - previous[2]
        if (
            rms <= self.rms
            and np.linalg.norm(delta) <= 0.02 + dt * 0.65
            and abs(yaw) <= 0.04 + dt * 1.5
            and abs(delta[2]) <= 0.04
        ):
            result.update(
                dx=float(delta[0]),
                dy=float(delta[1]),
                dyaw=yaw,
                tracking_ok=True,
                inliers=int(keep.sum()),
                rms_m=rms,
            )
        return result
