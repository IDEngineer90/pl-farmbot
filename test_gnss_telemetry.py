"""Stationary GPS telemetry and source separation, no robot hardware."""

import importlib.util
import json
import os
from pathlib import Path
import tempfile
import threading
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import gnss_telemetry as telemetry


class TestTelemetry(unittest.TestCase):
    def setUp(self):
        self.gps = SimpleNamespace(
            state_lock=threading.Lock(), lat=45.0, lon=-93.0, fix_quality=4,
            sats=20, hdop=0.7, current_heading=90.0, hpr_quality=1,
            last_gga_ts=99.8, last_hpr_ts=99.7,
        )

    def test_fresh_fixed_and_heading_are_diagnostics_not_verified_pose(self):
        data = telemetry.snapshot(self.gps, now=100.0)
        self.assertTrue(data["position_fresh"])
        self.assertTrue(data["heading_fresh"])
        self.assertTrue(data["rtk_fixed"])
        self.assertFalse(data["verified"])
        json.dumps(data, allow_nan=False)

    def test_old_and_future_samples(self):
        data = telemetry.snapshot(self.gps, now=103.0)
        self.assertFalse(data["position_fresh"])
        self.assertFalse(data["heading_fresh"])
        self.assertFalse(data["rtk_fixed"])
        self.assertFalse(telemetry.snapshot(self.gps, now=99.0)["heading_fresh"])

    def test_float_no_fix_no_heading(self):
        self.gps.fix_quality = 5
        self.gps.current_heading = None
        data = telemetry.snapshot(self.gps, now=100.0)
        self.assertTrue(data["position_fresh"])
        self.assertFalse(data["rtk_fixed"])
        self.assertFalse(data["heading_fresh"])
        self.gps.fix_quality = 0
        self.assertFalse(telemetry.snapshot(self.gps, now=100.0)["position_fresh"])

    def test_unavailable_or_uninitialized(self):
        self.assertIsNone(telemetry.snapshot(object()))
        self.gps.last_gga_ts = self.gps.last_hpr_ts = 0.0
        data = telemetry.snapshot(self.gps, now=100.0)
        self.assertIsNone(data["fix_age_s"])
        self.assertFalse(data["position_fresh"])

    def test_nonfinite_sample_can_be_serialized(self):
        self.gps.lat = self.gps.current_heading = float("nan")
        data = telemetry.snapshot(self.gps, now=100.0)
        self.assertFalse(data["position_fresh"])
        self.assertFalse(data["heading_fresh"])
        json.dumps(data, allow_nan=False)

    def test_native_mapping_and_telemetry_are_independent(self):
        env = {"ROVER_RTAB_RGBD": "1", "ROVER_GNSS": "1"}
        self.assertTrue(telemetry.gnss_requested(env))
        self.assertFalse(telemetry.legacy_gnss_navigation(env))
        self.assertFalse(telemetry.gnss_requested({}))
        self.assertTrue(telemetry.legacy_gnss_navigation({"ROVER_GNSS_VO": "1"}))


class TestParser(unittest.TestCase):
    def test_no_fix_clears_previous_position(self):
        driver_path = Path(__file__).with_name("gnss_rtk.py").resolve()
        fake_serial = SimpleNamespace(Serial=Mock())
        fake_ports = SimpleNamespace(find_gnss_port=Mock(return_value="/dev/ttyUSB99"))
        with tempfile.TemporaryDirectory() as temp:
            cwd = os.getcwd()
            try:
                os.chdir(temp)
                with (
                    patch.dict("sys.modules", {"serial": fake_serial, "serial_ports": fake_ports}),
                    patch.dict(os.environ, {"RTK_BAUD": "38400", "NTRIP_USER": "", "NTRIP_PASSWORD": ""}),
                    patch("threading.Thread") as thread,
                    patch("time.sleep"),
                ):
                    spec = importlib.util.spec_from_file_location("gnss_rtk_test", driver_path)
                    driver = importlib.util.module_from_spec(spec)
                    spec.loader.exec_module(driver)
                    fake_serial.Serial.assert_called_once_with("/dev/ttyUSB99", 38400, timeout=1)
                    # No NTRIP credentials: start only the reader.
                    self.assertEqual(thread.call_count, 1)
                    driver.parse_gga("$GNGGA,120000,4500.000,N,09300.000,W,4,20,0.7,10,M,,")
                    driver.parse_gnhpr("$GNHPR,120000,90.0,0.0,0.0,1,20*00")
                    self.assertTrue(telemetry.snapshot(driver)["rtk_fixed"])
                    driver.parse_gga("$GNGGA,120001,,,,,0,00,,,M,,")
                    data = telemetry.snapshot(driver)
                    self.assertEqual(data["fix_quality"], 0)
                    self.assertIsNone(data["lat"])
                    self.assertFalse(data["position_fresh"])
                    self.assertFalse(data["rtk_fixed"])
            finally:
                os.chdir(cwd)


class TestPortExclusion(unittest.TestCase):
    def test_override_conflict_even_when_paths_alias(self):
        p = Path(__file__).with_name("serial_ports.py").resolve()
        modules = {
            "serial": SimpleNamespace(),
            "serial.tools": SimpleNamespace(),
            "serial.tools.list_ports": SimpleNamespace(),
        }
        # Simulate pyserial's package hierarchy.
        modules["serial"].tools = modules["serial.tools"]
        modules["serial.tools"].list_ports = modules["serial.tools.list_ports"]
        spec = importlib.util.spec_from_file_location("ports_test", p)
        ports = importlib.util.module_from_spec(spec)
        with patch.dict("sys.modules", modules):
            spec.loader.exec_module(ports)
        with tempfile.TemporaryDirectory() as temp:
            device = Path(temp) / "ttyUSB0"
            device.touch()
            alias = Path(temp) / "stable"
            alias.symlink_to(device)
            with patch.dict(os.environ, {"ARDUINO_PORT": str(alias), "RTK_PORT": str(alias)}):
                with self.assertRaises(RuntimeError):
                    ports.find_arduino_port(exclude=[str(device)])
                with self.assertRaises(RuntimeError):
                    ports.find_gnss_port(exclude=[str(device)])


if __name__ == "__main__":
    unittest.main()
