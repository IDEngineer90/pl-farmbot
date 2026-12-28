"""Real SQLite and native mode tests. No camera, serial device or drive access."""

import contextlib
import io
import json
from pathlib import Path
import shutil
import subprocess
import tempfile
import time
import unittest
from unittest.mock import Mock, patch

from mapping import live
from test_mapping_sessions import create, config, ops, tools, adv, register, NS


class DefaultMode(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.folder = self.root / "rtabmap"
        self.folder.mkdir()
        self.db = self.folder / "warehouse.db"
        self.worker = self.root / "build/mapping/pl_rgbd_worker"
        self.worker.parent.mkdir(parents=True)
        self.worker.touch()
        self.cfg = config()
        self.handles = {}
        register(NS(register_tool=lambda **tool: self.handles.update({tool["name"]: tool})))
        self.platform = dict(mode="MANUAL", native_rgbd=True, last_cmd="S", maintenance_mode=False)
        self.launch = Mock()
        for change in (
            patch.object(ops, "ROOT", self.root),
            patch.object(adv, "PROJECT", self.root),
            patch.object(live, "runtime", return_value=self.root),
            patch.object(live, "runtime_dir", return_value=self.root),
            patch.object(live, "read_config", return_value=self.cfg),
            patch.object(tools, "read_project", return_value=self.cfg),
            patch.object(tools, "bridge", return_value=self.platform),
            patch.object(subprocess, "Popen", self.launch),
        ):
            change.start()
            self.addCleanup(change.stop)
        self.confirm = dict(park_confirmed=True, name="warehouse", mapping_confirmed=True)

    def call(self, action, **args):
        return json.loads(self.handles["robot_" + action]["handler"](args))

    def test_cli_defaults_and_explicit_modes(self):
        for extra in ([], [str(self.db)], ["localize", str(self.db)]):
            a = live.arguments([*extra, "--park-confirmed"])
            self.assertEqual((a.mode, a.database, a.confirm_mapping), ("localize", self.db, False))
        for mode in ("new", "extend"):
            a = live.arguments([mode, str(self.db), "--park-confirmed", "--confirm-mapping"])
            self.assertTrue(a.confirm_mapping)
            self.assertEqual(a.mode, mode)
        for argv in (
            [],
            ["new", str(self.db), "--park-confirmed"],
            ["extend", str(self.db), "--park-confirmed"],
            ["--confirm-mapping", "--park-confirmed"],
            ["auto", "--park-confirmed"],
        ):
            with self.assertRaises(SystemExit), contextlib.redirect_stderr(io.StringIO()):
                live.arguments(argv)

    def test_default_start_and_aliases(self):
        create(self.db)
        before = self.db.read_bytes()
        self.assertEqual(self.call("mapping_status")["map_state"], "available")
        for name in ("mapping_start", "mapping_load", "relocalize"):
            resp = self.call(name, park_confirmed=True)
            self.assertEqual(resp["requested"], "localize")
            self.assertFalse(resp["mapping_requested"])
            self.assertFalse(resp["tracking_confirmed"])
            argv = self.launch.call_args.args[0]
            self.assertEqual(argv[3:5], ["localize", str(self.db)])
            self.assertNotIn("--confirm-mapping", argv)
        self.assertEqual(self.db.read_bytes(), before)

    def test_absent_or_corrupt_does_not_trigger_mapping(self):
        self.assertEqual(self.call("mapping_status")["map_state"], "missing")
        self.assertIn("missing", self.call("mapping_start", park_confirmed=True)["error"])
        self.assertFalse(self.db.exists())
        self.db.write_bytes(b"broken")
        self.assertEqual(self.call("mapping_status")["map_state"], "unavailable")
        self.assertIn("error", self.call("mapping_start", park_confirmed=True))
        self.assertIn("error", self.call("mapping_create", **self.confirm))
        self.launch.assert_not_called()
        self.assertEqual(self.db.read_bytes(), b"broken")

    def test_explicit_creation_only(self):
        required = self.handles["robot_mapping_create"]["schema"]["parameters"]["required"]
        self.assertIn("mapping_confirmed", required)
        for tool in ("mapping_create", "mapping_extend"):
            for args in (
                dict(park_confirmed=True, name="warehouse"),
                dict(self.confirm, mapping_confirmed=1),
                dict(self.confirm, park_confirmed=False),
            ):
                self.assertIn("error", self.call(tool, **args))
        for args in (
            self.confirm,
            dict(park_confirmed=True, mode="new"),
            dict(park_confirmed=True, name="other"),
        ):
            self.assertIn("error", self.call("mapping_start", **args))
        self.launch.assert_not_called()
        self.assertEqual(self.call("mapping_create", **self.confirm)["requested"], "new")
        self.assertIn("--confirm-mapping", self.launch.call_args.args[0])

    def test_no_switch_during_capture_or_motion(self):
        create(self.db)
        marker = self.root / "capture.enabled"
        marker.write_text("a" * 32)
        self.assertIn("error", self.call("mapping_extend", **self.confirm))
        marker.unlink()
        self.platform["last_cmd"] = "F"
        self.assertIn("error", self.call("mapping_extend", **self.confirm))
        self.platform["last_cmd"] = "S"
        (self.root / "arm_scan_hold.json").touch()
        self.assertIn("error", self.call("mapping_start", park_confirmed=True))
        self.launch.assert_not_called()

    def test_status_distinguishes_mapping_and_lost_localization(self):
        for mode, recording in (("localize", False), ("new", True), ("extend", True)):
            stamp = time.time()
            info = dict(native_session="a" * 32, tracking=True, mode=mode, timestamp=stamp)
            ops.write(self.root / "mapping_status.json", info)
            reply = self.call("mapping_status")
            self.assertEqual(reply["mapping_active"], recording)
            self.assertEqual(reply["default_mode"], "localize")
        ops.write(
            self.root / "mapping_status.json", dict(info, mode="localize", timestamp=stamp - 1)
        )
        status = self.call("mapping_status")
        self.assertFalse(status["tracking"])
        self.assertFalse(status["localization_valid"])
        self.assertIn("retry localization", status["next_action"])
        self.launch.assert_not_called()

    def worker_process(self, argv, **kw):
        target = argv[2]
        self.assertNotEqual(target, self.db)
        if argv[3] == "localize":
            self.assertTrue(target.is_file())
            target.write_bytes(b"private changes")
        elif argv[3] == "new":
            self.assertFalse(self.db.exists())
            create(target)
        process = Mock()
        process.poll.return_value = None
        process.wait.return_value = 0
        return process

    def test_localization_uses_disposable_copy_even_on_tracking_loss(self):
        create(self.db)
        before = self.db.read_bytes()
        self.launch.side_effect = self.worker_process
        with patch.object(live, "monitor", side_effect=ValueError("tracking lost")):
            with self.assertRaisesRegex(ValueError, "tracking lost"):
                live.run(self.worker, self.db)
        self.assertEqual(self.launch.call_count, 1)
        argv = self.launch.call_args.args[0]
        self.assertEqual(argv[3], "localize")
        self.assertFalse(argv[2].exists())
        self.assertEqual(self.db.read_bytes(), before)
        self.assertFalse((self.root / "capture.enabled").exists())
        status = self.call("mapping_status")
        self.assertEqual(status["mode"], "localize")
        self.assertTrue(status["closed"])
        self.assertFalse(status["tracking"])

    def test_supervisor_refuses_implicit_mapping(self):
        for mode in ("new", "extend", "auto", "localize"):
            with self.assertRaises(ValueError):
                live.run(self.worker, self.db, mode)
        self.launch.assert_not_called()
        self.assertFalse(self.db.exists())

    def test_first_survey_published_only_on_clean_stop_and_not_sticky(self):
        self.launch.side_effect = self.worker_process
        with patch.object(live, "monitor", return_value=False):
            with self.assertRaisesRegex(ValueError, "discarded"):
                live.run(self.worker, self.db, "new", mapping_confirmed=True)
        self.assertFalse(self.db.exists())
        with patch.object(live, "monitor", return_value=True):
            receipt = live.run(self.worker, self.db, "new", mapping_confirmed=True)
            self.assertTrue(receipt["committed"])
            before = self.db.read_bytes()
            live.run(self.worker, self.db)
            self.assertEqual(self.launch.call_args.args[0][3], "localize")
            self.assertEqual(self.db.read_bytes(), before)
        self.assertEqual(list(self.folder.iterdir()), [self.db])

    def test_do_not_overwrite_concurrent_first_map(self):
        with self.assertRaises(ValueError):
            with live.sessions.creation(self.db) as (candidate, _):
                create(candidate)
                self.db.write_bytes(b"external")
        self.assertEqual(self.db.read_bytes(), b"external")


class NativePolicy(unittest.TestCase):
    @unittest.skipUnless(shutil.which("g++"), "C++ development tools unavailable")
    def test_real_mode_parameters(self):
        src = r"""
        #include "mapping/native_mode.hpp"
        #include <map>
        #include <cassert>
        int main() {
            for (std::string name: {"localize","extend","new"}) {
                NativeMode mode(name);
                std::map<std::string,std::string> p;
                mode.configure(p);
                assert(mode.savesMap()==(name!="localize"));
                assert(mode.needsExistingMap()==(name!="new"));
                assert(p["Mem/IncrementalMemory"]==(name=="localize"?"false":"true"));
                assert(p["RGBD/CreateOccupancyGrid"]==(name=="localize"?"false":"true"));
                assert(p["Mem/InitWMWithAllNodes"]==(name!="new"?"true":"false"));
                assert(p["Rtabmap/StartNewMapOnLoopClosure"]==(name=="extend"?"true":"false"));
            }
            try { NativeMode bad("auto"); return 1; }
            catch(const std::invalid_argument &) { return 0; }
        }"""
        with tempfile.TemporaryDirectory() as folder:
            binary = Path(folder) / "mode"
            subprocess.run(
                [
                    "g++",
                    "-Wall",
                    "-Werror",
                    "-std=c++17",
                    "-I",
                    str(Path(__file__).parent),
                    "-x",
                    "c++",
                    "-",
                    "-o",
                    binary,
                ],
                input=src.encode(),
                check=True,
            )
            subprocess.run([binary], check=True)
