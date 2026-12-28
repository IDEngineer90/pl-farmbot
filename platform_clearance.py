"""Read-only RealSense camera-sector clearance summary, not motion approval."""
import math
import numpy as np


def describe_clearance(left, right, left_scale, right_scale, *, frame_ts, now,
                       max_age_s, expect_right, band_half, clearance_m,
                       minimum_valid_fraction=0.25):
    def valid_number(v):
        return isinstance(v, (float, int)) and not isinstance(v, bool) and math.isfinite(v)

    if not valid_number(clearance_m) or clearance_m <= 0 or clearance_m > 6:
        raise ValueError("clearance_m must be positive and at most 6")
    age = now - frame_ts if valid_number(frame_ts) else None
    unknown = {"state": "unknown", "distance_m": None, "valid_fraction": 0.0}
    base = {"msg": "clearance", "clearance_m": clearance_m, "frame_age_s": age,
            "movement_authorized": False, "frame": "camera_sectors",
            "note": "Camera zones only; not a robot swept-volume or collision check. Wrist camera must be in verified navigation pose."}
    if age is None or not 0 <= age <= max_age_s or left is None or (expect_right and right is None):
        return {**base, "fresh": False, "state": "unknown",
                "reason": "missing_or_stale_depth", "zones": {k: dict(unknown) for k in ("left", "center", "right")}}

    def sections(frame, scale):
        if not valid_number(scale) or scale <= 0 or frame.ndim != 2 or min(frame.shape) < 4:
            raise ValueError("invalid depth frame or depth scale")
        h, w = frame.shape
        band = frame[max(0,h//2-band_half):min(h,h//2+band_half), :]
        result = []
        for zone in np.array_split(band, 4, axis=1):
            metres = zone.astype(float) * scale
            valid = np.isfinite(metres) & (metres > 0) & (metres <= 6)
            fraction = float(np.count_nonzero(valid) / zone.size) if zone.size else 0.0
            result.append((float(metres[valid].min()) if valid.any() else None, fraction))
        return result

    l = sections(left, left_scale)
    r = sections(right, right_scale) if expect_right else None
    groups = {"left": l[:1], "center": l[1:3], "right": l[3:]} if r is None else {
        "left": l[1:3], "center": l[2:] + r[:2], "right": r[2:]}
    zones = {}
    for key, group in groups.items():
        samples = [d for d, _ in group if d is not None]
        dist = min(samples) if samples else None
        frac = min(f for _, f in group)
        state = ("blocked" if dist is not None and dist <= clearance_m else
                 "unknown" if dist is None or frac < minimum_valid_fraction else "clear")
        zones[key] = {"state": state, "distance_m": dist, "valid_fraction": round(frac, 3)}
    overall = "blocked" if any(z["state"] == "blocked" for z in zones.values()) else (
        "unknown" if any(z["state"] == "unknown" for z in zones.values()) else "clear")
    return {**base, "fresh": True, "state": overall, "zones": zones}
