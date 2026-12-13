# test_battery_monitor.py - tests for battery_monitor.main()'s
# embedded-thread behavior: the stop_event used by PL3.7.py's on_close()
# to disconnect cleanly, and the energy-accounting gap guard (don't
# attribute a whole BLE-outage gap's energy to the single reading either
# side of it). litime_ble isn't installed in this dev environment (same
# as the rest of this project's BLE code), so it's stubbed via
# sys.modules injection before battery_monitor is imported - no real
# Bluetooth or event loop touches hardware here.
#
# Each fake client's session __aexit__ sets stop_event itself, right
# after disconnecting - this makes "ran one pass, then stopped" fully
# deterministic (no asyncio.gather task-scheduling race against a
# separate "stopper" coroutine).

import asyncio
import datetime
import importlib
import os
import sys
import tempfile
import threading
import time
import types
import unittest
from dataclasses import dataclass, field


@dataclass
class _FakeStatus:
    voltage_v: float = 51.2
    current_a: float = -5.0
    power_w: float = -256.0
    remaining_ah: float = 80.0
    capacity_ah: float = 100.0
    soc_percent: float = 80.0
    cell_volts_v: list = field(default_factory=lambda: [3.2] * 16)
    cell_temp_c: float = 25.0
    bms_temp_c: float = 25.0
    charge_state: str = "discharging"

    def to_dict(self):
        return dict(self.__dict__)


class _FakeClient:
    """Stands in for litime_ble.BatteryClient. Yields `readings` in
    order from stream(), then sets `stop_on_exit` (if given) the moment
    session() disconnects - so a test can assert "ran exactly one pass,
    then stopped cleanly" without racing a separate stopper coroutine."""

    def __init__(self, address=None, name=None):
        self.address = address
        self.readings = []
        self.connected = False
        self.stop_on_exit = None

    def session(self):
        client = self

        class _Session:
            async def __aenter__(self_inner):
                client.connected = True
                return client

            async def __aexit__(self_inner, *exc):
                client.connected = False
                if client.stop_on_exit is not None:
                    client.stop_on_exit.set()
        return _Session()

    async def stream(self, interval_s=3.0):
        for status in self.readings:
            yield status


def _install_fake_litime_ble():
    module = types.ModuleType("litime_ble")
    module.BatteryClient = _FakeClient
    sys.modules["litime_ble"] = module


class BatteryMonitorTests(unittest.TestCase):
    def setUp(self):
        _install_fake_litime_ble()
        self._tmpdir = tempfile.TemporaryDirectory()
        os.environ["ROVER_PROJECT_DIR"] = self._tmpdir.name
        os.environ["BATTERY_MAC"] = "AA:BB:CC:DD:EE:FF"

        import fault_log
        importlib.reload(fault_log)
        fault_log.FAULT_LOG_FILE = os.path.join(self._tmpdir.name, "fault_log.jsonl")

        global battery_monitor
        import battery_monitor
        importlib.reload(battery_monitor)
        battery_monitor.STATE_FILE = os.path.join(self._tmpdir.name, "battery_state.json")
        battery_monitor.LOG_FILE = os.path.join(self._tmpdir.name, "battery_log.jsonl")
        battery_monitor.MOTION_LOG_FILE = os.path.join(self._tmpdir.name, "motion_log.jsonl")
        battery_monitor.MISSION_RESET_MARKER = os.path.join(self._tmpdir.name, "mission_reset.json")
        battery_monitor.SEEDLING_ENERGY_LOG_FILE = os.path.join(self._tmpdir.name, "seedling_energy.jsonl")
        battery_monitor.log_fault = fault_log.log_fault

    def tearDown(self):
        self._tmpdir.cleanup()
        sys.modules.pop("litime_ble", None)

    def _seed_state(self, last_reading_ts):
        battery_monitor._save_state_atomic({
            "last_reading_ts": last_reading_ts,
            "mission_wh_consumed": 0.0,
            "today_wh_consumed": 0.0,
            "today_date": datetime.date.today().isoformat(),
        })

    # ------------------------------------------------------------------
    def test_default_mac_used_when_env_unset(self):
        del os.environ["BATTERY_MAC"]
        importlib.reload(battery_monitor)
        self.assertEqual(battery_monitor.BATTERY_MAC, "C8:47:80:46:BC:ED")

    def test_env_mac_overrides_default(self):
        os.environ["BATTERY_MAC"] = "11:22:33:44:55:66"
        importlib.reload(battery_monitor)
        self.assertEqual(battery_monitor.BATTERY_MAC, "11:22:33:44:55:66")

    # ------------------------------------------------------------------
    def test_stop_event_disconnects_cleanly_after_one_pass(self):
        stop_event = threading.Event()
        client = _FakeClient(address=battery_monitor.BATTERY_MAC)
        client.readings = [_FakeStatus()]
        client.stop_on_exit = stop_event
        battery_monitor.BatteryClient = lambda address=None: client

        asyncio.run(battery_monitor.main(stop_event=stop_event))

        self.assertFalse(client.connected)
        self.assertTrue(stop_event.is_set())

    def test_stop_event_already_set_never_connects(self):
        stop_event = threading.Event()
        stop_event.set()
        client = _FakeClient(address=battery_monitor.BATTERY_MAC)
        client.readings = [_FakeStatus()]
        battery_monitor.BatteryClient = lambda address=None: client

        asyncio.run(battery_monitor.main(stop_event=stop_event))

        self.assertFalse(client.connected)

    # ------------------------------------------------------------------
    def test_large_gap_does_not_count_as_energy(self):
        self._seed_state(last_reading_ts=time.time() - 120.0)
        stop_event = threading.Event()
        client = _FakeClient(address=battery_monitor.BATTERY_MAC)
        client.readings = [_FakeStatus(power_w=-256.0)]
        client.stop_on_exit = stop_event
        battery_monitor.BatteryClient = lambda address=None: client

        asyncio.run(battery_monitor.main(stop_event=stop_event))

        state = battery_monitor._load_state()
        self.assertEqual(state["mission_wh_consumed"], 0.0)

    def test_normal_gap_does_count_as_energy(self):
        self._seed_state(last_reading_ts=time.time() - 3.0)
        stop_event = threading.Event()
        client = _FakeClient(address=battery_monitor.BATTERY_MAC)
        client.readings = [_FakeStatus(power_w=-256.0)]
        client.stop_on_exit = stop_event
        battery_monitor.BatteryClient = lambda address=None: client

        asyncio.run(battery_monitor.main(stop_event=stop_event))

        state = battery_monitor._load_state()
        self.assertGreater(state["mission_wh_consumed"], 0.0)

    # ------------------------------------------------------------------
    def test_retry_backoff_is_interrupted_by_stop_event(self):
        """A dropped connection must not make shutdown wait out the full
        RETRY_BACKOFF_S - the backoff sleep is polled in small increments
        and must exit as soon as stop_event is set partway through."""
        stop_event = threading.Event()

        class _FailingClient(_FakeClient):
            def session(self_inner):
                raise RuntimeError("connection lost")

        client = _FailingClient(address=battery_monitor.BATTERY_MAC)
        battery_monitor.BatteryClient = lambda address=None: client
        battery_monitor.RETRY_BACKOFF_S = 30.0

        def _stop_soon():
            time.sleep(0.05)
            stop_event.set()

        threading.Thread(target=_stop_soon, daemon=True).start()

        start = time.time()
        asyncio.run(battery_monitor.main(stop_event=stop_event))
        elapsed = time.time() - start

        self.assertLess(elapsed, 5.0)

    def test_repeated_start_stop_cycles_disconnect_cleanly_each_time(self):
        """Simulates PL3.7 being closed and reopened several times without
        a Pi reboot: each cycle must end with the fake BLE client cleanly
        disconnected and no leftover state blocking the next run."""
        for _ in range(3):
            stop_event = threading.Event()
            client = _FakeClient(address=battery_monitor.BATTERY_MAC)
            client.readings = [_FakeStatus()]
            client.stop_on_exit = stop_event
            battery_monitor.BatteryClient = lambda address=None: client

            asyncio.run(battery_monitor.main(stop_event=stop_event))

            self.assertFalse(client.connected)
            self.assertTrue(stop_event.is_set())


if __name__ == "__main__":
    unittest.main()
