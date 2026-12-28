"""vo_motion.py - rigid motion from 3-D point correspondences (Kabsch).

The testable core of the D435 visual odometry: given matched 3-D points in two
frames, recover the rigid transform. numpy only (already a plugin dependency).
"""

import math
import numpy as np


def rigid_motion_3d(P, Q):
    """P,Q: (N,3) corresponding points. Returns R,t with Q ~ P@R.T + t, and rms
    residual. Requires N>=3, non-collinear. Raises ValueError if degenerate."""
    P = np.asarray(P, float)
    Q = np.asarray(Q, float)
    if P.shape != Q.shape or P.ndim != 2 or P.shape[1] != 3 or len(P) < 3:
        raise ValueError("need matching (N,3), N>=3")
    pc, qc = P.mean(0), Q.mean(0)
    H = (P - pc).T @ (Q - qc)
    if np.linalg.matrix_rank(H) < 2:
        raise ValueError("degenerate correspondences")
    U, S, Vt = np.linalg.svd(H)
    d = np.sign(np.linalg.det(Vt.T @ U.T))
    R = Vt.T @ np.diag([1, 1, d]) @ U.T
    t = qc - R @ pc
    rms = float(np.sqrt(np.mean(np.sum((Q - (P @ R.T + t)) ** 2, axis=1))))
    return R, t, rms


def yaw_from_R(R):
    return float(math.atan2(R[1, 0], R[0, 0]))
