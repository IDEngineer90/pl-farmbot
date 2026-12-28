"""Read-only eye-in-hand spatial planning. All distances in mm.
No collision certification or physical movement is performed here.
"""
import numpy as np
from ar4_pose_math import rotation_from_pose, euler_from_rotation

def vec(value, n):
    a = np.asarray(value, dtype=float)
    if a.shape != (n,) or not np.isfinite(a).all():
        raise ValueError("invalid finite vector")
    return a

def rotation(value):
    r = np.asarray(value, dtype=float)
    if r.shape != (3, 3) or not np.isfinite(r).all() or not np.allclose(r.T @ r, np.eye(3), atol=1e-5) or not np.isclose(np.linalg.det(r), 1, atol=1e-5):
        raise ValueError("invalid rotation")
    return r

def transform(pose, r_cam, t_cam, tcp_offset, points):
    pose = vec(pose, 6)
    r = rotation_from_pose(*pose[3:])
    p = np.asarray(points, dtype=float)
    if p.ndim != 2 or p.shape[1] != 3 or len(p) < 3 or not np.isfinite(p).all():
        raise ValueError("at least three finite camera points required")
    flange = p @ rotation(r_cam).T + vec(t_cam, 3)
    relative = flange - vec(tcp_offset, 3)
    base = flange @ r.T + pose[:3]
    center = np.median(base, axis=0)
    _, s, axes = np.linalg.svd(base - base.mean(axis=0), full_matrices=False)
    return {"center_base_mm": center.tolist(),
            "relative_tcp_flange_axes_mm": np.median(relative, axis=0).tolist(),
            "distance_mm": float(np.linalg.norm(np.median(relative, axis=0))),
            "principal_axis_base": axes[0].tolist(),
            "axis_ratio": float(s[0] / max(s[1], 1e-9)),
            "sample_count": len(p)}

def grasp_candidates(center, axis, tcp_offset, approach_mm, axis_ratio):
    """Top-down candidate poses; assumes flange +Z approach, +X closing.
    These conventions MUST be confirmed against installed fingers.
    """
    center = vec(center, 3)
    axis = vec(axis, 3)
    offset = vec(tcp_offset, 3)
    if not np.isfinite(approach_mm) or not 20 <= approach_mm <= 200 or axis_ratio < 2:
        raise ValueError("ambiguous object axis or invalid approach distance")
    axis[2] = 0
    if np.linalg.norm(axis) < 0.5:
        raise ValueError("object not suitable for planar grasp")
    axis /= np.linalg.norm(axis)
    z = np.array([0., 0., -1.])
    x = np.cross(axis, z)
    result = []
    for sign in (1, -1):
        xx = sign * x
        r = np.column_stack((xx, np.cross(z, xx), z))
        angles = euler_from_rotation(r)
        if not np.allclose(rotation_from_pose(*angles), r, atol=1e-6):
            raise ValueError("Euler conversion singularity")
        flange = center - r @ offset
        pre = flange - z * approach_mm
        result.append({"grasp_flange_pose_mm_deg": [*flange.tolist(), *angles],
                       "pregrasp_flange_pose_mm_deg": [*pre.tolist(), *angles],
                       "collision_checked": False, "execution_allowed": False})
    return result
