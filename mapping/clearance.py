"""Conservative depth-only check of the next swept volume, in base coordinates.

Unobserved space cannot clear a movement. A single forward view will normally
refuse turns. These checks complement, never replace, PL's fast sector veto.
"""

import math
import numpy as np
from robot_navigation import number


def mount(cfg):
    r = np.asarray(cfg["R_body_camera"], dtype=float)
    t = np.asarray(cfg["t_body_camera_m"], dtype=float)
    if (
        r.shape != (3, 3)
        or t.shape != (3,)
        or not np.isfinite(t).all()
        or not np.allclose(r.T @ r, np.eye(3), atol=1e-5)
        or abs(np.linalg.det(r) - 1) > 1e-5
    ):
        raise ValueError("measured optical-to-base rigid transform required")
    return r, t


def volume(cfg):
    # Bounds include the tracks, carriage, parked arm and every attachment.
    v = cfg["sweep"]
    f, b, w, h, m, tol = (
        v[k]
        for k in ("front_m", "rear_m", "half_width_m", "height_m", "margin_m", "floor_tolerance_m")
    )
    if (
        not all(number(x) and 0.001 <= x <= 4 for x in (f, b, w, h, m, tol))
        or tol > 0.05
        or h <= 2 * tol
    ):
        raise ValueError("invalid swept volume")
    return f, b, w, h, m, tol


def guard_config(cfg, env, nav_cfg):
    f, b, w, _, m, _ = volume(cfg)
    if (
        cfg["sweep"].get("verified") is not True
        or nav_cfg["footprint_radius_m"] < math.hypot(max(f, b), w)
        or m < env["stopping_margin_m"]
        # 250 ms sensor age plus the 300 ms software motion window.
        or m < env["drive_speed_mps"] * 0.55
    ):
        raise ValueError("review footprint, stopping distance and depth coverage")


def assess(raw, intr, cfg):
    fx, fy, cx, cy, scale = intr
    if raw.shape != (480, 640) or not all(map(number, intr)) or min(fx, fy, scale) <= 0:
        raise ValueError("invalid depth frame")
    r, t = mount(cfg)
    f, b, w, h, m, tol = volume(cfg)
    radius = math.hypot(max(f, b), w) + m
    # Include all pixels, including low objects outside PL's center band.
    z = raw.astype(np.float32) * scale
    u = (np.arange(640, dtype=np.float32) - cx) / fx
    v = (np.arange(480, dtype=np.float32)[:, None] - cy) / fy
    x, y, height = [
        (a * u + d * v + c) * z + offset
        for (a, d, c), offset in zip(r.astype(np.float32), t.astype(np.float32))
    ]
    valid = (z > 0) & (z <= 4)
    hazard = valid & (height <= h + m) & (np.abs(height) > tol)
    floor = valid & (np.abs(height) <= tol)
    outside = (x >= f) | (x <= -b) | (np.abs(y) >= w)
    forward = (x >= f) & (x <= f + m) & (np.abs(y) <= w + m)
    turn = outside & (x * x + y * y <= radius**2)

    # Require observed support and line-of-sight throughout each newly
    # occupied column. Floor gaps, occluded space and FOV edges are unknown.
    def check(area, turning):
        if np.any(area & hazard):
            return "blocked"
        dx = 0.05
        x0, x1, side = (-radius, radius, radius) if turning else (f, f + m, w + m)
        nx, ny = math.ceil((x1 - x0) / dx), math.ceil(2 * side / dx)
        if nx * ny > 40000:
            return "unknown"
        xx, yy = np.meshgrid(x0 + (np.arange(nx) + 0.5) * dx, -side + (np.arange(ny) + 0.5) * dx)
        needed = np.ones_like(xx, dtype=bool)
        if turning:
            needed = ((xx >= f - dx) | (xx <= -b + dx) | (abs(yy) >= w - dx)) & (
                xx**2 + yy**2 <= (radius + dx) ** 2
            )
        support = area & floor
        ix = np.floor((x[support] - x0) / dx).astype(int)
        iy = np.floor((y[support] + side) / dx).astype(int)
        seen = np.zeros_like(needed)
        ok = (ix >= 0) & (ix < nx) & (iy >= 0) & (iy < ny)
        seen[iy[ok], ix[ok]] = True
        if not needed.any() or not seen[needed].all():
            return "unknown"
        px, py = xx[needed] - t[0], yy[needed] - t[1]
        for level in np.linspace(2 * tol, h + m, 1 + math.ceil((h + m) / dx)):
            a, d, c = [i * px + j * py + k * (level - t[2]) for i, j, k in r.T]
            if np.any(c <= 0):
                return "unknown"
            col = np.rint(fx * a / c + cx).astype(int)
            row = np.rint(fy * d / c + cy).astype(int)
            if not ((0 <= col) & (col < 640) & (0 <= row) & (row < 480)).all():
                return "unknown"
            if not (valid[row, col] & (z[row, col] >= c)).all():
                return "unknown"
        return "clear"

    spin = check(turn, True)
    return {"F": check(forward, False), "L": spin, "R": spin}


def require_sweep(record, pose, code, now):
    if (
        code not in ("F", "L", "R")
        or not pose.get("native_session")
        or any(record.get(k) != pose.get(k) for k in ("native_session", "camera_session"))
        or not number(record.get("timestamp"))
        or not 0 <= now - record["timestamp"] <= 0.25
        or record.get("states", {}).get(code) != "clear"
    ):
        raise ValueError("swept area blocked, stale or unobserved")
