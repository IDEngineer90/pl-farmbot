"""Mapping lifecycle tools (hermes_plugin/rover_control/mapping_tools.py).
No physical worker binary or camera is involved - subprocess.Popen is
mocked, and operator_store.fcntl is faked so action_lock() (Linux-only
upstream) can be exercised on any platform."""
import json
import subprocess
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import patch

from test_arm_relative import RelativeFake, tools, ARM_STATE
from rover_control import register
from rover_control import advanced_tools as adv
from rover_control import operator_store as ops
from rover_control import mapping_tools as mt


class _FakeFcntl:
    """Stands in for the real (Linux-only) fcntl module."""
    LOCK_EX = 1
    LOCK_NB = 2
    LOCK_UN = 4

    @staticmethod
    def flock(f, flags):
        return None


class _FakeProc:
    def __init__(self, pid=4242, exit_after=None, refuse_terminate=False):
        self.pid = pid
        self._exit_after = exit_after
        self._start = time.monotonic()
        self.terminated = False
        self.killed = False
        self._refuse_terminate = refuse_terminate

    def poll(self):
        if self.killed:
            return 0
        if self._exit_after is None:
            return None
        return 0 if time.monotonic() - self._start >= self._exit_after else None

    def terminate(self):
        self.terminated = True

    def kill(self):
        self.killed = True

    def wait(self, timeout=None):
        if self.killed or not self._refuse_terminate:
            return 0
        raise subprocess.TimeoutExpired(cmd="worker", timeout=timeout)


class MappingToolsTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        root = Path(self.tmp.name)
        self.runtime = root / "mapping_runtime"
        self.fake_arm = RelativeFake()
        self.patches = [
            patch.object(mt, "MAPPING_RUNTIME", self.runtime),
            patch.object(mt, "WORKER_EXIT_TIMEOUT_S", 0.3),
            patch.object(adv, "PROJECT", root),
            patch.object(ops, "ROOT", root / "ops_root"),
            patch.object(ops, "fcntl", _FakeFcntl),
            patch.object(tools, "_arm", self.fake_arm),
            patch.object(tools, "_ARM_MAINTENANCE", False),
            patch.object(tools, "_arm_stop_generation", 0),
        ]
        for p in self.patches:
            p.start()
            self.addCleanup(p.stop)
        ARM_STATE.note_disconnected()
        ARM_STATE.note_connected()
        ARM_STATE.mark_calibrated(range(1, 10))
        ARM_STATE.advance("READY")
        self.addCleanup(ARM_STATE.note_disconnected)
        mt._proc = None
        mt._proc_db_path = None
        self.addCleanup(self._reset_proc)

    def _reset_proc(self):
        mt._proc = None
        mt._proc_db_path = None

    def write_envelope(self, parked=True):
        joints = list(self.fake_arm.joints) if parked else [0., 0., 0., 0., 0., 0.]
        ext = list(self.fake_arm.ext_axes) if parked else [0., 0., 0.]
        (adv.PROJECT / "autonomy_envelope.json").write_text(
            json.dumps({"park_joints": joints, "park_ext_axes": ext}))

    def call(self, name, **args):
        return json.loads(getattr(mt, name)(args))

    # -- robot_mapping_status --

    def test_status_no_file(self):
        result = self.call("robot_mapping_status")
        self.assertFalse(result["worker_running"])
        self.assertFalse(result["tracking"])
        self.assertIn("no status.json", result["reason"])

    def test_status_fresh_tracking(self):
        self.runtime.mkdir(parents=True)
        (self.runtime / "status.json").write_text(json.dumps(
            {"status": "tracking", "updated_ts": time.time()}))
        result = self.call("robot_mapping_status")
        self.assertTrue(result["tracking"])
        self.assertFalse(result["stale"])

    def test_status_stale_not_tracking(self):
        self.runtime.mkdir(parents=True)
        (self.runtime / "status.json").write_text(json.dumps(
            {"status": "tracking", "updated_ts": time.time() - 30}))
        result = self.call("robot_mapping_status")
        self.assertTrue(result["stale"])
        self.assertFalse(result["tracking"])

    # -- robot_mapping_start --

    def test_start_requires_db_path(self):
        result = self.call("robot_mapping_start", operator_confirmed=True)
        self.assertIn("db_path", result["error"])

    def test_start_requires_operator_confirmed(self):
        result = self.call("robot_mapping_start",
                            db_path=str(Path(self.tmp.name) / "map.db"))
        self.assertIn("operator_confirmed", result["error"])

    def test_start_rejects_existing_db(self):
        db = Path(self.tmp.name) / "existing.db"
        db.write_text("x")
        result = self.call("robot_mapping_start", db_path=str(db), operator_confirmed=True)
        self.assertIn("refusing to overwrite", result["error"])

    def test_start_rejects_when_already_running(self):
        mt._proc = _FakeProc()
        result = self.call("robot_mapping_start",
                            db_path=str(Path(self.tmp.name) / "map.db"),
                            operator_confirmed=True)
        self.assertIn("already running", result["error"])

    def test_start_rejects_when_envelope_uncommissioned(self):
        result = self.call("robot_mapping_start",
                            db_path=str(Path(self.tmp.name) / "map.db"),
                            operator_confirmed=True)
        self.assertIn("not commissioned", result["error"])

    def test_start_rejects_when_not_parked(self):
        self.write_envelope(parked=False)
        result = self.call("robot_mapping_start",
                            db_path=str(Path(self.tmp.name) / "map.db"),
                            operator_confirmed=True)
        self.assertIn("outside commissioned park", result["error"])

    @patch("rover_control.mapping_tools.subprocess.Popen")
    def test_start_success(self, popen):
        popen.return_value = _FakeProc(pid=777)
        self.write_envelope(parked=True)
        db_path = str(Path(self.tmp.name) / "new_map.db")
        result = self.call("robot_mapping_start", db_path=db_path, operator_confirmed=True)
        self.assertTrue(result["started"])
        self.assertEqual(result["pid"], 777)
        marker = self.runtime / "capture.enabled"
        self.assertTrue(marker.exists())
        self.assertEqual(marker.read_text(), result["session"])
        popen.assert_called_once_with([mt.WORKER_BINARY, str(self.runtime), db_path])

    # -- robot_mapping_stop --

    def test_stop_already_stopped(self):
        result = self.call("robot_mapping_stop")
        self.assertTrue(result["stopped"])
        self.assertTrue(result["already_stopped"])

    def test_stop_removes_capture_marker(self):
        self.runtime.mkdir(parents=True)
        marker = self.runtime / "capture.enabled"
        marker.write_text("session123")
        self.call("robot_mapping_stop")
        self.assertFalse(marker.exists())

    def test_stop_graceful_exit(self):
        mt._proc = _FakeProc(exit_after=0.05)
        mt._proc_db_path = "foo.db"
        result = self.call("robot_mapping_stop")
        self.assertTrue(result["stopped"])
        self.assertFalse(result["forced"])
        self.assertEqual(result["db_path"], "foo.db")

    def test_stop_forced_kill_after_timeout(self):
        proc = _FakeProc(exit_after=None, refuse_terminate=True)
        mt._proc = proc
        mt._proc_db_path = "bar.db"
        result = self.call("robot_mapping_stop")
        self.assertTrue(result["forced"])
        self.assertTrue(proc.terminated)
        self.assertTrue(proc.killed)

    # -- robot_mapping_save --

    def test_save_success(self):
        self.runtime.mkdir(parents=True)
        (self.runtime / "status.json").write_text(json.dumps(
            {"database_saved": True, "status": "stopped"}))
        result = self.call("robot_mapping_save")
        self.assertTrue(result["saved"])

    def test_save_fails_without_database_saved(self):
        self.runtime.mkdir(parents=True)
        (self.runtime / "status.json").write_text(json.dumps(
            {"database_saved": False, "status": "stopped"}))
        result = self.call("robot_mapping_save")
        self.assertIn("database_saved", result["error"])

    # -- honest stubs --

    def test_load_not_supported(self):
        result = self.call("robot_mapping_load")
        self.assertFalse(result["supported"])
        self.assertIn("worker.cpp", result["reason"])

    def test_relocalize_not_supported(self):
        result = self.call("robot_relocalize")
        self.assertFalse(result["supported"])
        self.assertIn("localization mode", result["reason"])


class RegistrationTests(unittest.TestCase):
    def test_registration(self):
        found = {}

        class Context:
            def register_tool(self, **tool):
                found[tool["name"]] = tool

        register(Context())
        manifest = (Path(__file__).parent / "hermes_plugin" / "rover_control"
                    / "plugin.yaml").read_text()
        names = ("robot_mapping_status robot_mapping_start robot_mapping_stop "
                  "robot_mapping_save robot_mapping_load robot_relocalize").split()
        for name in names:
            self.assertRegex(manifest, r"\n  - " + name + r"(\n|\s)")
            self.assertIs(found[name]["handler"], getattr(mt, name))
            spec = found[name]["schema"]["parameters"]
            self.assertFalse(spec["additionalProperties"])
            self.assertLessEqual(set(spec.get("required", [])), spec["properties"].keys())


if __name__ == "__main__":
    unittest.main()
