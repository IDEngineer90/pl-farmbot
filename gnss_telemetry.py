"""Read-only UM982 telemetry, independent of the active localization writer."""

import math
import time


def gnss_requested(env):
    return any(env.get(k) == "1" for k in ("ROVER_GNSS", "ROVER_GNSS_VO", "ROVER_GNSS_NAV"))


def legacy_gnss_navigation(env):
    # Receiving GPS alone must not activate the old AUTO waypoint state machine.
    return env.get("ROVER_GNSS_VO") == "1"


def _number(value):
    return type(value) in (int, float) and math.isfinite(value)


def _age(now, stamp):
    return now - stamp if _number(stamp) and 0 < stamp <= now else None


def snapshot(receiver, now=None, max_age_s=2.0):
    if not hasattr(receiver, "state_lock"):
        return None
    with receiver.state_lock:
        now = time.time() if now is None else now
        lat, lon = receiver.lat, receiver.lon
        quality = receiver.fix_quality
        heading = receiver.current_heading
        fix_age = _age(now, receiver.last_gga_ts)
        heading_age = _age(now, receiver.last_hpr_ts)
        position_fresh = (
            fix_age is not None and fix_age <= max_age_s
            and quality in (1, 2, 4, 5)
            and _number(lat) and abs(lat) <= 90
            and _number(lon) and abs(lon) <= 180
        )
        heading_fresh = (
            heading_age is not None and heading_age <= max_age_s
            and _number(heading) and 0 <= heading < 360
        )
        return dict(
            msg="gps", mock=False, verified=False,
            lat=lat if _number(lat) else None,
            lon=lon if _number(lon) else None,
            heading_deg=heading if _number(heading) else None,
            fix_quality=quality, satellites=receiver.sats,
            hdop=receiver.hdop if _number(receiver.hdop) else None,
            heading_quality=receiver.hpr_quality,
            fix_age_s=fix_age, heading_age_s=heading_age,
            position_fresh=position_fresh,
            heading_fresh=heading_fresh,
            rtk_fixed=position_fresh and quality == 4,
        )


def position_ready(receiver):
    data = snapshot(receiver)
    return data is not None and data["position_fresh"]
