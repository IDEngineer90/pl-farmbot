"""test_gnss_vo_fusion.py - synthetic GGA/GNHPR/VO samples, no hardware."""

import json
import math
import os
import tempfile
import unittest
from gnss_vo_fusion import GnssVoFusion, geodetic_to_ecef, ecef_to_enu

LAT0, LON0 = 45.0, -93.0
_A, _E2 = 6378137.0, 6.69437999014e-3


def north_point(m):
    return (LAT0 + m / 111132.0, LON0)


def east_point(m):
    n = _A / math.sqrt(1 - _E2 * math.sin(math.radians(LAT0)) ** 2)
    return (LAT0, LON0 + m / (math.radians(1) * n * math.cos(math.radians(LAT0))))


def fused(**kw):
    args = dict(map_id="farm_enu", heading_offset_deg=0.0, baseline_m=1.0)
    args.update(kw)
    return GnssVoFusion(**args)


def init(f, ts=1000.0, heading=90.0):
    f.add_gnss(LAT0, LON0, 4, ts)
    f.add_heading(heading, True, ts)
    return f


class TestEnu(unittest.TestCase):
    def test_north_east(self):
        o = geodetic_to_ecef(LAT0, LON0, 0)
        for pt, ex, ey in ((north_point(10), 0.0, 10.0), (east_point(10), 10.0, 0.0)):
            e = geodetic_to_ecef(pt[0], pt[1], 0)
            x, y, _ = ecef_to_enu(e[0] - o[0], e[1] - o[1], e[2] - o[2], LAT0, LON0)
            self.assertAlmostEqual(x, ex, delta=0.05)
            self.assertAlmostEqual(y, ey, delta=0.05)


class TestHeading(unittest.TestCase):
    def test_conversion(self):
        for h, want in ((0, 90), (90, 0), (180, -90), (270, 180)):
            f = init(fused(), heading=h)
            self.assertAlmostEqual(f.contract(1000.0)["yaw_deg"], want, delta=1e-6)

    def test_mount_offset(self):
        f = init(fused(heading_offset_deg=10.0), heading=0)
        self.assertAlmostEqual(f.contract(1000.0)["yaw_deg"], 80.0, delta=1e-6)

    def test_wrap_update(self):
        # Equal prior/measurement variance -> gain 0.5, so ONE update lands on
        # the seam midpoint (180.0). Repeated updates converge across the seam;
        # the point is the innovation wraps to +0.2 deg, never -359.8.
        f = init(fused(), heading=270.1)  # yaw ~ +179.9
        for i in range(10):
            f.add_heading(269.9, True, 1000.1 + 0.01 * i)  # yaw ~ -179.9
        self.assertAlmostEqual(f.contract(1000.2)["yaw_deg"], -179.9, delta=0.03)


class TestGating(unittest.TestCase):
    def test_init_sequence(self):
        f = fused()
        self.assertEqual(f.contract(0)["reason"], "awaiting_rtk_fixed_fix")
        f.add_gnss(LAT0, LON0, 4, 1000.0)
        self.assertEqual(f.contract(1000.0)["reason"], "awaiting_heading")
        f.add_heading(90, True, 1000.0)
        self.assertTrue(f.contract(1000.0)["verified"])

    def test_float_never_inits(self):
        f = fused()
        f.add_gnss(LAT0, LON0, 5, 1000.0)
        f.add_heading(90, True, 1000.0)
        self.assertFalse(f.initialized)

    def test_stale_gnss_and_heading(self):
        f = init(fused())
        self.assertEqual(f.contract(1002.0)["reason"], "gnss_stale")
        f.add_gnss(LAT0, LON0, 4, 1002.0)
        self.assertEqual(f.contract(1002.0)["reason"], "heading_stale")
        f.add_heading(90, True, 1002.0)
        self.assertTrue(f.contract(1002.0)["verified"])

    def test_bad_heading_quality_ignored(self):
        f = init(fused())
        f.add_heading(0, False, 1000.5)  # invalid quality -> ignored
        self.assertAlmostEqual(f.contract(1000.5)["yaw_deg"], 0.0, delta=1e-6)


class TestFusion(unittest.TestCase):
    def test_vo_direction(self):
        f = init(fused(), heading=90)  # facing east, yaw 0
        f.add_vo(1.0, 0.0, 0.0, 1000.1)
        c = f.contract(1000.1)
        self.assertAlmostEqual(c["x_m"], 1.0, delta=1e-6)
        self.assertAlmostEqual(c["y_m"], 0.0, delta=1e-6)
        f2 = init(fused(), heading=0)  # facing north, yaw 90
        f2.add_vo(1.0, 0.0, 0.0, 1000.1)
        self.assertAlmostEqual(f2.contract(1000.1)["y_m"], 1.0, delta=1e-6)

    def test_drift_corrected_by_rtk(self):
        f = init(fused(gnss_latency_s=0.0))
        t = 1000.0
        for i in range(1, 51):
            t = 1000.0 + 0.1 * i
            f.add_vo(0.021, 0.0, 0.0, t)  # 5% over-report
            f.add_gnss(*east_point(0.02 * i), 4, t)
            f.add_heading(90, True, t)
        c = f.contract(t)
        self.assertTrue(c["verified"])
        self.assertAlmostEqual(c["x_m"], 1.0, delta=0.05)

    def test_outlier_rejected_then_reanchor(self):
        f = init(fused())
        far = east_point(50)
        for i in range(4):
            f.add_gnss(far[0], far[1], 4, 1000.1 + 0.1 * i)
            self.assertAlmostEqual(f.contract(1000.0 + 0.1 * i)["x_m"], 0.0, delta=0.01)
        f.add_gnss(far[0], far[1], 4, 1000.5)  # 5th -> re-anchor
        self.assertTrue(any(a["type"] == "gnss_reanchor" for a in f.anomalies))
        self.assertAlmostEqual(f.contract(1000.5)["x_m"], 50.0, delta=0.01)

    def test_vo_loss_invents_no_motion(self):
        f = init(fused())
        for i in range(10):
            f.add_vo(0.5, 0.0, 0.0, 1000.0 + 0.1 * i, tracking_ok=False)
        c = f.contract(1001.0)
        self.assertAlmostEqual(c["x_m"], 0.0, delta=1e-9)
        self.assertFalse(c["verified"])
        self.assertGreater(c["position_error_m"], 0.05)

    def test_error_honest(self):
        f = init(fused())
        self.assertAlmostEqual(
            f.contract(1000.0)["position_error_m"], math.sqrt(2) * 0.02, delta=1e-6
        )
        self.assertGreater(
            f.contract(1001.0)["position_error_m"], f.contract(1000.0)["position_error_m"]
        )


class TestContract(unittest.TestCase):
    def test_shape_and_atomic_write(self):
        f = init(fused())
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "localization.json")
            payload = f.write_contract(p, 1000.0)
            with open(p) as fh:
                on_disk = json.load(fh)
            self.assertEqual(on_disk, payload)
            for k in (
                "verified",
                "map_id",
                "timestamp",
                "x_m",
                "y_m",
                "yaw_deg",
                "position_error_m",
            ):
                self.assertIn(k, on_disk)
            f.write_contract(p, 1000.1)  # rewrite replaces cleanly
            with open(p) as fh:
                self.assertEqual(json.load(fh)["timestamp"], 1000.1)
            self.assertEqual([n for n in os.listdir(d) if n.startswith(".loc_")], [])


if __name__ == "__main__":
    unittest.main()
