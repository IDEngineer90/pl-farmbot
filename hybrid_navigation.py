"""GPS waypoint decisions & RTAB-Map fallback selection; no motor ownership."""
import math


def number(v):
    return type(v) in (int, float) and math.isfinite(v)


def coordinate(v):
    return isinstance(v, (tuple, list)) and len(v) == 2 and all(map(number, v)) and abs(v[0]) <= 90 and abs(v[1]) <= 180


def distance(a, b):
    p, q = map(math.radians, (a[0], b[0]))
    dp, dl = math.radians(b[0]-a[0]), math.radians(b[1]-a[1])
    h = math.sin(dp/2)**2 + math.cos(p)*math.cos(q)*math.sin(dl/2)**2
    return 6371000 * 2 * math.asin(math.sqrt(min(1, max(0, h))))


def bearing(a, b):
    p, q = map(math.radians, (a[0], b[0]))
    d = math.radians(b[1]-a[1])
    return math.degrees(math.atan2(math.sin(d)*math.cos(q), math.cos(p)*math.sin(q)-math.sin(p)*math.cos(q)*math.cos(d))) % 360


def checked_config(cfg):
    if not isinstance(cfg, dict) or cfg.get("verified") is not True or cfg.get("outdoor_depth_coverage_verified") is not True:
        raise ValueError("outdoor GPS and swept depth geometry must be physically commissioned")
    if type(cfg.get("heading_quality")) is not int or not coordinate(cfg.get("fence_center")):
        raise ValueError("measured GNHPR solution quality and fence center required")
    for k, lo, hi in (("heading_offset_deg", -360, 360), ("fence_radius_m", 1, 1000),
                      ("max_fix_age_s", .1, 2), ("arrival_radius_m", .15, 2),
                      ("clearance_m", .6, 6), ("emergency_distance_m", .25, 2),
                      ("heading_deadband_deg", 5, 30)):
        if not number(cfg.get(k)) or not lo <= cfg[k] <= hi:
            raise ValueError("invalid " + k)
    if cfg["emergency_distance_m"] >= cfg["clearance_m"] or type(cfg.get("turn_sign")) is not int or cfg["turn_sign"] not in (-1, 1):
        raise ValueError("invalid stop threshold or turn direction")
    return cfg


def gps_ready(gps, cfg):
    try:
        checked_config(cfg)
        return (gps.get("rtk_fixed") is True and gps.get("heading_fresh") is True
                and gps.get("heading_quality") == cfg["heading_quality"]
                and coordinate([gps.get("lat"), gps.get("lon")])
                and all(number(gps.get(k)) and 0 <= gps[k] <= cfg["max_fix_age_s"]
                        for k in ("fix_age_s", "heading_age_s"))
                and number(gps.get("heading_deg")) and 0 <= gps["heading_deg"] < 360)
    except (ValueError, TypeError, AttributeError):
        return False


def source(gps, cfg, rtab_ready):
    """Preferred source for a NEW route, not authority to resume an old one."""
    if gps_ready(gps, cfg):
        return "rtk_gps"
    return "rtabmap" if rtab_ready is True else "unavailable"


def inside_fence(point, cfg):
    # Reserve the full reviewed stopping/clearance margin at the boundary.
    return coordinate(point) and distance(point, cfg["fence_center"]) <= cfg["fence_radius_m"] - cfg["clearance_m"]


def decision(gps, cfg, goal, depth):
    if not gps_ready(gps, cfg):
        return "S", "gps_unavailable"
    point = [gps["lat"], gps["lon"]]
    if not inside_fence(point, cfg) or not inside_fence(goal, cfg):
        return "S", "outside_gps_fence"
    if distance(point, goal) <= cfg["arrival_radius_m"]:
        return "S", "arrived"
    if not isinstance(depth, dict) or depth.get("fresh") is not True:
        return "S", "depth_unavailable"
    zones = depth.get("zones", {})
    if any(zones.get(k, {}).get("state") not in ("clear", "blocked") for k in ("left", "center", "right")):
        return "S", "depth_unknown"
    if any(not number(zones[k].get("distance_m")) or zones[k]["distance_m"] <= cfg["emergency_distance_m"]
           for k in ("left", "center", "right")):
        return "S", "obstacle_emergency"
    heading = (gps["heading_deg"] + cfg["heading_offset_deg"]) % 360
    err = math.remainder(bearing(point, goal)-heading, 360) * cfg["turn_sign"]
    if zones["center"]["state"] == "blocked":
        # Avoidance: only turn toward observed free space; no blind forward.
        clear = [k for k in ("left", "right") if zones[k]["state"] == "clear"]
        if not clear:
            return "S", "obstacle_blocked"
        side = max(clear, key=lambda k: zones[k]["distance_m"])
        return ("L" if side == "left" else "R"), "avoid"
    if abs(err) > cfg["heading_deadband_deg"]:
        side = "right" if err > 0 else "left"
        if zones[side]["state"] != "clear":
            return "S", "turn_blocked"
        return ("R" if side == "right" else "L"), "align"
    if all(zones[k]["state"] == "clear" for k in ("left", "center", "right")):
        return "F", "navigate"
    return "S", "forward_blocked"
