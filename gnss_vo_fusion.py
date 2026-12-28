"""gnss_vo_fusion.py - pure RTK + dual-antenna heading + visual-odometry fusion.

Phase-4 localization producer core. No hardware imports (same pattern as
drive_pulse.py / arduino_watchdog.py): gnss_rtk.py's parsed GGA/GNHPR and a
D435 visual-odometry source are INJECTED as plain samples; this module owns
the 2-D EKF, quality gating and the localization.json contract writer.

Frame conventions (match TASK_TOOLS.md):
  * map frame = local ENU anchored at a configured surveyed origin, or the
    first RTK-fixed fix (x east, y north, metres)
  * yaw positive CCW from map +x, degrees in (-180, 180]
  * GNHPR heading is degrees CW from true north of the ANTENNA BASELINE;
    robot-forward heading = GNHPR + calibrated mounting offset;
    yaw = 90 - robot_forward_heading (wrapped)

Fail-closed rules:
  * never verified before an RTK-FIXED fix AND a valid heading initialize state
  * verified only while: last RTK-fixed fix fresh, heading fresh, and
    estimated position error <= configured bound
  * GNSS outliers are Mahalanobis-gated; repeated rejection re-anchors with
    inflated uncertainty and an anomaly flag - never a silent jump
  * VO tracking loss invents no motion; uncertainty grows with elapsed time
    until the bound is exceeded and verified flips false
"""

import json
import math
import os
import tempfile

_A = 6378137.0
_E2 = 6.69437999014e-3


def _wrap(a):
    while a > math.pi:
        a -= 2 * math.pi
    while a <= -math.pi:
        a += 2 * math.pi
    return a


def geodetic_to_ecef(lat_deg, lon_deg, h=0.0):
    lat, lon = math.radians(lat_deg), math.radians(lon_deg)
    n = _A / math.sqrt(1 - _E2 * math.sin(lat) ** 2)
    return (
        (n + h) * math.cos(lat) * math.cos(lon),
        (n + h) * math.cos(lat) * math.sin(lon),
        (n * (1 - _E2) + h) * math.sin(lat),
    )


def ecef_to_enu(dx, dy, dz, lat0_deg, lon0_deg):
    lat0, lon0 = math.radians(lat0_deg), math.radians(lon0_deg)
    sl, cl = math.sin(lat0), math.cos(lat0)
    so, co = math.sin(lon0), math.cos(lon0)
    return (
        -so * dx + co * dy,
        -sl * co * dx - sl * so * dy + cl * dz,
        cl * co * dx + cl * so * dy + sl * dz,
    )


def _m_mul(a, b):
    return [
        [sum(a[i][k] * b[k][j] for k in range(len(b))) for j in range(len(b[0]))]
        for i in range(len(a))
    ]


def _m_t(a):
    return [list(r) for r in zip(*a)]


def _m_add(a, b):
    return [[a[i][j] + b[i][j] for j in range(len(a[0]))] for i in range(len(a))]


def _eye(n, s=1.0):
    return [[s if i == j else 0.0 for j in range(n)] for i in range(n)]


class GnssVoFusion:
    """heading_offset_deg and baseline_m are REQUIRED and must be physically
    measured - there is no approved default (same rule as trajectory_geometry).
    fix_sigma_m maps GGA quality -> 1-sigma metres (4=fixed, 5=float, 1=single)."""

    def __init__(
        self,
        map_id,
        heading_offset_deg,
        baseline_m,
        *,
        origin=None,
        max_position_error_m=0.05,
        gnss_timeout_s=1.5,
        heading_timeout_s=1.5,
        vo_drift_frac=0.02,
        vo_yaw_drift_rad_per_m=0.01,
        max_speed_mps=0.3,
        gnss_latency_s=0.1,
        heading_sigma_deg_per_m=0.2,
        chi2_2dof=9.21,
        chi2_1dof=6.63,
        reanchor_after_rejects=5,
        fix_sigma_m=None,
        antenna_xy_m=(0.0, 0.0)
    ):
        if not isinstance(baseline_m, (int, float)) or baseline_m <= 0:
            raise ValueError("baseline_m must be a measured positive length")
        if not math.isfinite(baseline_m) or not -360 <= heading_offset_deg <= 360:
            raise ValueError("invalid antenna calibration")
        if len(antenna_xy_m) != 2 or not all(math.isfinite(x) for x in antenna_xy_m):
            raise ValueError("measured antenna position required")
        self.antenna = antenna_xy_m
        self.map_id = map_id
        self.offset = float(heading_offset_deg)
        self.baseline = float(baseline_m)
        self.origin = origin  # (lat, lon, alt) or None
        self.max_err = max_position_error_m
        self.gnss_timeout = gnss_timeout_s
        self.head_timeout = heading_timeout_s
        self.vo_drift = vo_drift_frac
        self.vo_yaw_drift = vo_yaw_drift_rad_per_m
        self.vmax = max_speed_mps
        self.latency = gnss_latency_s
        self.sig_h = math.radians(heading_sigma_deg_per_m / self.baseline)
        self.chi2_2 = chi2_2dof
        self.chi2_1 = chi2_1dof
        self.reanchor_n = reanchor_after_rejects
        self.fix_sigma = fix_sigma_m or {4: 0.02, 5: 0.30, 2: 1.0, 1: 2.0}
        self._x = [0.0, 0.0, 0.0]
        self._P = _eye(3, 1e6)
        self._init_pos = None
        self._init_yaw = None
        self.initialized = False
        self._last_fixed_ts = None
        self._last_head_ts = None
        self._last_motion_ts = None
        self._last_q = None
        self._rejects = 0
        from collections import deque

        self.anomalies = deque(maxlen=128)
        self._bad_heading = self._bad_position = False
        self._seen = {}

    def _new(self, channel, ts, *values):
        if not all(type(x) in (int, float) and math.isfinite(x) for x in (ts, *values)):
            return False
        if ts <= self._seen.get(channel, -math.inf):
            return False
        self._seen[channel] = ts
        return True

    # ---- inputs ----
    def add_gnss(self, lat, lon, fix_quality, ts, alt=0.0):
        if not self._new("gps", ts, lat, lon, alt) or abs(lat) > 90 or abs(lon) > 180:
            return
        self._last_q = fix_quality
        self._bad_position = True
        if self.origin is None and fix_quality == 4:
            self.origin = (lat, lon, alt)
        if self.origin is None:
            return
        e = geodetic_to_ecef(lat, lon, alt)
        o = geodetic_to_ecef(*self.origin)
        zx, zy, _ = ecef_to_enu(
            e[0] - o[0], e[1] - o[1], e[2] - o[2], self.origin[0], self.origin[1]
        )
        if not self.initialized:
            if fix_quality == 4:
                self._last_fixed_ts = ts
                self._bad_position = False
                self._init_pos = (zx, zy)
                self._try_init(ts)
            return
        sig = self.fix_sigma.get(fix_quality)
        if sig is None:
            return
        r = sig**2 + (self.vmax * self.latency) ** 2
        self._pos_update(*self._base_xy(zx, zy, self._x[2]), r, ts, fix_quality)

    def add_heading(self, heading_deg, quality_ok, ts):
        if not self._new("yaw", ts, heading_deg):
            return
        self._bad_heading = True
        if quality_ok is not True or not 0 <= heading_deg <= 360:
            return
        yaw = _wrap(math.radians(90.0 - (heading_deg + self.offset)))
        if not self.initialized:
            self._last_head_ts = ts
            self._bad_heading = False
            self._init_yaw = yaw
            self._try_init(ts)
            return
        nu = _wrap(yaw - self._x[2])
        s = self._P[2][2] + self.sig_h**2
        if nu * nu / s > self.chi2_1:
            self.anomalies.append({"type": "heading_outlier", "ts": ts, "nu_deg": math.degrees(nu)})
            return
        self._last_head_ts = ts
        self._bad_heading = False
        k = [self._P[i][2] / s for i in range(3)]
        for i in range(3):
            self._x[i] += k[i] * nu
            for j in range(3):
                self._P[i][j] -= k[i] * self._P[2][j]
        self._x[2] = _wrap(self._x[2])

    def add_vo(self, dx, dy, dyaw, ts, tracking_ok=True):
        """Body-frame delta (metres, radians) since the previous VO sample."""
        if (
            not self.initialized
            or tracking_ok is not True
            or not self._new("vo", ts, dx, dy, dyaw)
            or abs(dyaw) > math.pi
        ):
            return
        c, s = math.cos(self._x[2]), math.sin(self._x[2])
        mx, my = c * dx - s * dy, s * dx + c * dy
        f = _eye(3)
        f[0][2] = -s * dx - c * dy
        f[1][2] = c * dx - s * dy
        self._x = [self._x[0] + mx, self._x[1] + my, _wrap(self._x[2] + dyaw)]
        d = math.hypot(dx, dy)
        q = _eye(3)
        q[0][0] = q[1][1] = (self.vo_drift * d) ** 2 + 1e-6
        q[2][2] = (self.vo_yaw_drift * d) ** 2 + 1e-6
        self._P = _m_add(_m_mul(_m_mul(f, self._P), _m_t(f)), q)
        self._last_motion_ts = ts

    # ---- internals ----
    def _base_xy(self, x, y, yaw):
        a, b = self.antenna
        c, s = math.cos(yaw), math.sin(yaw)
        return x - c * a + s * b, y - s * a - c * b

    def _try_init(self, ts):
        if self._init_pos is not None and self._init_yaw is not None:
            self._x = [*self._base_xy(*self._init_pos, self._init_yaw), self._init_yaw]
            self._P = _eye(3)
            self._P[0][0] = self._P[1][1] = self.fix_sigma[4] ** 2
            self._P[2][2] = self.sig_h**2
            self.initialized = True
            self._last_motion_ts = ts

    def _pos_update(self, zx, zy, r, ts, q):
        nu = [zx - self._x[0], zy - self._x[1]]
        s = [[self._P[0][0] + r, self._P[0][1]], [self._P[1][0], self._P[1][1] + r]]
        det = s[0][0] * s[1][1] - s[0][1] * s[1][0]
        if det <= 0:
            return
        si = [[s[1][1] / det, -s[0][1] / det], [-s[1][0] / det, s[0][0] / det]]
        m = nu[0] * (si[0][0] * nu[0] + si[0][1] * nu[1]) + nu[1] * (
            si[1][0] * nu[0] + si[1][1] * nu[1]
        )
        if m > self.chi2_2:
            self._rejects += 1
            self.anomalies.append({"type": "gnss_outlier", "ts": ts, "mahalanobis": m})
            if self._rejects >= self.reanchor_n and q == 4:
                self._x[0], self._x[1] = zx, zy
                self._P[0][0] = self._P[1][1] = (self.fix_sigma[4] * 10) ** 2
                self._P[0][1] = self._P[1][0] = 0.0
                self._rejects = 0
                self.anomalies.append({"type": "gnss_reanchor", "ts": ts})
            return
        self._rejects = 0
        k = [
            [
                (self._P[i][0] * si[0][0] + self._P[i][1] * si[1][0]),
                (self._P[i][0] * si[0][1] + self._P[i][1] * si[1][1]),
            ]
            for i in range(3)
        ]
        self._x[0] += k[0][0] * nu[0] + k[0][1] * nu[1]
        self._x[1] += k[1][0] * nu[0] + k[1][1] * nu[1]
        self._x[2] = _wrap(self._x[2] + k[2][0] * nu[0] + k[2][1] * nu[1])
        kh = _m_mul(k, [[1, 0, 0], [0, 1, 0]])
        self._P = _m_mul(_m_add(_eye(3), [[-v for v in row] for row in kh]), self._P)
        if q == 4:
            self._last_fixed_ts = ts
            self._bad_position = False
            self._last_motion_ts = ts

    def _effective_P(self, now):
        dt = max(0.0, now - (self._last_motion_ts or now))
        p = [row[:] for row in self._P]
        p[0][0] += (self.vmax * dt) ** 2
        p[1][1] += (self.vmax * dt) ** 2
        p[2][2] += (0.1 * dt) ** 2
        return p

    # ---- outputs ----
    def contract(self, now):
        if not self.initialized:
            reason = "awaiting_rtk_fixed_fix" if self._init_pos is None else "awaiting_heading"
            return {
                "verified": False,
                "reason": reason,
                "map_id": self.map_id,
                "timestamp": now,
                "x_m": None,
                "y_m": None,
                "yaw_deg": None,
                "position_error_m": None,
            }
        p = self._effective_P(now)
        err = math.sqrt(p[0][0] + p[1][1])
        gnss_age = now - self._last_fixed_ts if self._last_fixed_ts is not None else 1e9
        head_age = now - self._last_head_ts if self._last_head_ts is not None else 1e9
        reason = None
        if not 0 <= gnss_age <= self.gnss_timeout:
            reason = "gnss_stale"
        elif not 0 <= head_age <= self.head_timeout:
            reason = "heading_stale"
        elif self._bad_heading or self._bad_position or self._last_q != 4:
            reason = "measurement_rejected"
        elif not math.isfinite(err) or err > self.max_err:
            reason = "error_bound_exceeded"
        return {
            "verified": reason is None,
            "reason": reason,
            "map_id": self.map_id,
            "timestamp": now,
            "x_m": self._x[0],
            "y_m": self._x[1],
            "yaw_deg": math.degrees(_wrap(self._x[2])),
            "position_error_m": err,
            "fix_quality": self._last_q,
            "gnss_age_s": gnss_age,
            "heading_age_s": head_age,
        }

    def write_contract(self, path, now):
        payload = self.contract(now)
        d = os.path.dirname(os.path.abspath(path))
        fd, tmp = tempfile.mkstemp(dir=d, prefix=".loc_", suffix=".tmp")
        try:
            with os.fdopen(fd, "w") as f:
                json.dump(payload, f)
                f.flush()
                os.fsync(f.fileno())
            os.replace(tmp, path)
        finally:
            if os.path.exists(tmp):
                os.unlink(tmp)
        return payload
