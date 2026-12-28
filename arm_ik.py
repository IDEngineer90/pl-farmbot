"""Numerical standard-DH flange IK and bounded joint samples. No I/O."""

import hashlib
import json
import math
import numpy as np
from ar4_pose_math import rotation_from_pose
from robot_trajectory import dh, vector


def rotation_vector(r):
    """SO(3) logarithm with a separate near-pi branch."""
    angle = math.acos(np.clip((np.trace(r) - 1) * 0.5, -1.0, 1.0))
    skew = np.array([r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1]])
    if angle < 1e-7:
        return 0.5 * skew
    if math.pi - angle < 1e-5:
        axis = np.linalg.eigh(r + r.T)[1][:, -1]
        return axis * (angle if axis @ skew >= 0 else -angle)
    return skew * (0.5 * angle / math.sin(angle))


def exp_rotation(v):
    angle = np.linalg.norm(v)
    if angle < 1e-10:
        return np.eye(3)
    x, y, z = v / angle
    k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + math.sin(angle) * k + (1 - math.cos(angle)) * k @ k


class ArmModel:
    def __init__(self, geometry, defaults_bytes):
        self.digest = hashlib.sha256(defaults_bytes).hexdigest()
        if geometry.get("verified") is not True or geometry.get("config_sha256") != self.digest:
            raise ValueError("verified geometry matching controller defaults required")
        self.rows = np.array([vector(row, 5) for row in geometry["dh"]])
        if self.rows.shape != (6, 5) or not np.all(np.abs(self.rows[:, 4]) == 1):
            raise ValueError("six signed standard-DH rows required")
        cfg = json.loads(defaults_bytes)
        self.lo = -vector([cfg[f"J{i}NegLim"] for i in range(1, 7)], 6)
        self.hi = vector([cfg[f"J{i}PosLim"] for i in range(1, 7)], 6)
        if np.any(self.lo >= self.hi):
            raise ValueError("invalid controller limits")

    def forward(self, joints):
        transform = np.eye(4)
        for (a, d, alpha, offset, sign), q in zip(self.rows, joints):
            transform = transform @ dh(a, d, math.radians(alpha), math.radians(offset + sign * q))
        return transform

    def _fit(self, xyz, rot, seed, tolerance):
        q = seed.copy()
        for _ in range(100):
            t = np.eye(4)
            axes = []
            for (a, d, alpha, off, sgn), angle in zip(self.rows, q):
                axes.append((sgn * t[:3, 2], t[:3, 3]))
                t = t @ dh(a, d, math.radians(alpha), math.radians(off + sgn * angle))
            dp = xyz - t[:3, 3]
            dr = rotation_vector(rot @ t[:3, :3].T)
            pos, ang = float(np.linalg.norm(dp)), math.degrees(np.linalg.norm(dr))
            if pos <= tolerance and ang <= 0.1:
                return dict(joints=q.tolist(), residual_mm=pos, residual_deg=ang)
            J = np.array([np.r_[np.cross(z, t[:3, 3] - p), 100 * z] for z, p in axes]).T
            step = np.degrees(J.T @ np.linalg.solve(J @ J.T + 4 * np.eye(6), np.r_[dp, 100 * dr]))
            new = np.clip(q + step / max(1, np.max(np.abs(step)) / 8), self.lo, self.hi)
            if np.linalg.norm(new - q) < 1e-8:
                break
            q = new
        return None

    def solve(self, target_base_mm, rpy_deg, seed_joints=None, tolerance_mm=0.5):
        xyz = vector(target_base_mm, 3)
        rot = rotation_from_pose(*vector(rpy_deg, 3))
        if type(tolerance_mm) not in (int, float) or not 0.01 <= tolerance_mm <= 5:
            raise ValueError("invalid tolerance")
        seed = (self.lo + self.hi) / 2 if seed_joints is None else vector(seed_joints, 6)
        if np.any(seed < self.lo) or np.any(seed > self.hi):
            raise ValueError("seed outside limits")
        rng = np.random.default_rng(42)
        results = []
        for q in [seed, *rng.uniform(self.lo, self.hi, (7, 6))]:
            fit = self._fit(xyz, rot, q, tolerance_mm)
            if fit and all(
                np.linalg.norm(np.subtract(fit["joints"], v["joints"])) > 0.5 for v in results
            ):
                results.append(fit)
        results.sort(key=lambda v: np.linalg.norm(seed - v["joints"]))
        return {
            "solutions": results,
            "status": "solved" if results else "no_solution",
            "frame": "ar4_base",
            "endpoint": "flange",
            "execution_allowed": False,
        }

    def line(self, start, target_base_mm, rpy_deg=None):
        q = vector(start, 6)
        if np.any(q < self.lo) or np.any(q > self.hi):
            raise ValueError("start outside limits")
        t = self.forward(q)
        p, r = t[:3, 3], t[:3, :3]
        delta = vector(target_base_mm, 3) - p
        rv = (
            np.zeros(3)
            if rpy_deg is None
            else rotation_vector(rotation_from_pose(*vector(rpy_deg, 3)) @ r.T)
        )
        n = max(
            1,
            math.ceil(np.linalg.norm(delta) / 10),
            math.ceil(math.degrees(np.linalg.norm(rv)) / 3),
        )
        if n > 20:
            raise ValueError("line exceeds 20 segment review limit")
        path = []
        for i in range(1, n + 1):
            fit = self._fit(p + delta * i / n, exp_rotation(rv * i / n) @ r, q, 0.1)
            if not fit or np.max(np.abs(fit["joints"] - q)) > 8:
                raise ValueError("unreachable or discontinuous IK branch")
            q = np.array(fit["joints"])
            path.append(q.tolist())
        return path
