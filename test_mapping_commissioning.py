"""Stationary commissioning: fake camera and worker, no hardware commands."""

import copy
import io
import contextlib
import json
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

from mapping import live, rgbd
from mapping.frame_feed import native_clear
from test_native_mapping import config, packet, pair, TOKEN, SID, SERIAL
from test_mapping_sessions import create
import test_localization_default as default_tests


def platform_status():
    return dict(
        msg="status", mode="MANUAL", last_cmd="S", native_rgbd=True,
        phase4_live=False, first_map_live=False, drive_pending=False,
        metric_active=False, maintenance_mode=False, obstacle_tripped=False,
        scan_hold=None, camera_serial=SERIAL, motion_epoch="stationary-epoch",
    )


def unmeasured_config():
    cfg = config()
    cfg["position_error_m"] = None
    cfg["sweep"]["floor_tolerance_m"] = None
    return cfg


class CommissioningTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.directory = self.root / "frames"
        self.directory.mkdir()
        self.cfg = unmeasured_config()
        self.db = live.commissioning_database(self.root, "warehouse")
        self.normal_db = self.root / "rtabmap/warehouse.db"
        self.worker = self.root / "fake_worker"
        self.epoch = (platform_status()["motion_epoch"], False)
        self.status = Mock(return_value=self.epoch)
        for p in (
            patch.object(live, "runtime", return_value=self.root),
            patch.object(live, "runtime_dir", return_value=self.directory),
            patch.object(live, "read_config", return_value=self.cfg),
            patch.object(live, "read_commissioning_epoch", self.status),
        ):
            p.start()
            self.addCleanup(p.stop)

    def test_unmeasured_values_only_accepted_for_commissioning(self):
        before = copy.deepcopy(self.cfg)
        with self.assertRaises(ValueError):
            live.validate(self.cfg)
        matrix = live.validate(self.cfg, live.COMMISSIONING_MODE)
        self.assertEqual(list(map(float, matrix)), [0,0,1,0,-1,0,0,0,0,-1,0,0])
        self.assertEqual(self.cfg, before)
        self.cfg["position_error_m"] = 0.1
        with self.assertRaises(ValueError):
            live.validate(self.cfg)
        for cfg in (
            dict(before, verified=True),
            dict(before, camera_serial=""),
            dict(before, map_id="../warehouse"),
            dict(before, sweep=dict(before["sweep"], verified=True)),
        ):
            with self.assertRaises(ValueError):
                live.validate(cfg, live.COMMISSIONING_MODE)

    def test_explicit_admission_and_reserved_path(self):
        for db, mode, confirmed, isolated in (
            (self.db, live.COMMISSIONING_MODE, False, True),
            (self.db, live.COMMISSIONING_MODE, True, False),
            (self.db, live.COMMISSIONING_MODE, True, 1),
            (self.normal_db, live.COMMISSIONING_MODE, True, True),
            (self.db, "new", True, False),
            (self.db, "extend", True, False),
            (self.db, "localize", False, False),
        ):
            with self.assertRaises(ValueError):
                live.check_request(self.cfg, db, mode, confirmed, drives_isolated=isolated)
        live.check_request(self.cfg, self.db, live.COMMISSIONING_MODE, True, drives_isolated=True)
        self.db.parent.mkdir(parents=True)
        self.db.touch()
        with self.assertRaises(ValueError):
            live.check_request(self.cfg, self.db, live.COMMISSIONING_MODE, True, drives_isolated=True)

    def test_linked_folder_refused(self):
        self.db.parent.parent.mkdir()
        self.db.parent.symlink_to(self.root, target_is_directory=True)
        with self.assertRaises(ValueError):
            live.commissioning_database(self.root, "warehouse")

    def test_cli_admission(self):
        base = [live.COMMISSIONING_MODE, str(self.db), "--park-confirmed", "--confirm-mapping"]
        with contextlib.redirect_stderr(io.StringIO()):
            with self.assertRaises(SystemExit):
                live.arguments(base)
            with self.assertRaises(SystemExit):
                live.arguments(["--park-confirmed", "--drives-isolated"])
        args = live.arguments([*base, "--drives-isolated"])
        self.assertTrue(args.drives_isolated)
        self.assertEqual(args.mode, live.COMMISSIONING_MODE)

    def test_all_stationary_status_fields_checked(self):
        baseline = platform_status()
        self.assertEqual(live.commissioning_epoch(baseline, self.cfg), self.epoch)
        for key, replacement in {
            "msg": "error", "mode": "AUTO", "last_cmd": "F", "native_rgbd": False,
            "phase4_live": True, "first_map_live": True, "drive_pending": True,
            "metric_active": True, "maintenance_mode": True, "obstacle_tripped": "true",
            "scan_hold": "active", "camera_serial": "other", "motion_epoch": "",
        }.items():
            with self.subTest(key=key):
                with self.assertRaises(ValueError):
                    live.commissioning_epoch(dict(baseline, **{key: replacement}), self.cfg)
                incomplete = dict(baseline)
                del incomplete[key]
                with self.assertRaises(ValueError):
                    live.commissioning_epoch(incomplete, self.cfg)

    def test_existing_obstacle_latch_accepted_only_for_diagnostic_admission(self):
        baseline = platform_status()
        baseline["obstacle_tripped"] = True
        snapshot = live.commissioning_epoch(baseline, self.cfg)
        self.assertEqual(snapshot, (self.epoch[0], True))
        self.status.return_value = snapshot
        live.require_commissioning_stationary(self.cfg, snapshot, self.root)
        # A changed latch, even with the same motion epoch, aborts.
        with self.assertRaisesRegex(ValueError, "obstacle latch"):
            live.require_commissioning_stationary(self.cfg, self.epoch, self.root)
        for key in ("phase4_live", "first_map_live", "drive_pending"):
            with self.assertRaisesRegex(ValueError, key):
                live.commissioning_epoch(dict(baseline, **{key: True}), self.cfg)
        with self.assertRaisesRegex(ValueError, "last_cmd"):
            live.commissioning_epoch(dict(baseline, last_cmd="F"), self.cfg)

    def test_guard_rejects_motion_or_config_change(self):
        live.require_commissioning_stationary(self.cfg, self.epoch, self.root)
        self.status.return_value = ("changed-epoch", False)
        with self.assertRaisesRegex(ValueError, "interrupted"):
            live.require_commissioning_stationary(self.cfg, self.epoch, self.root)
        self.status.return_value = self.epoch
        (self.root / "arm_scan_hold.json").touch()
        with self.assertRaises(ValueError):
            live.require_commissioning_stationary(self.cfg, self.epoch, self.root)
        (self.root / "arm_scan_hold.json").unlink()
        with patch.object(live, "read_config", return_value=dict(self.cfg, map_id="other")):
            with self.assertRaises(ValueError):
                live.require_commissioning_stationary(self.cfg, self.epoch, self.root)

    def test_tracker_freshness_and_no_operational_pose(self):
        tracker = live.CommissioningTracker(self.cfg, TOKEN)
        record = tracker.snapshot(packet(), 100)
        self.assertTrue(record["camera_tracking"])
        for key in ("tracking_ok", "verified", "localization_valid", "execution_allowed"):
            self.assertIs(record[key], False)
        for key in ("map_id", "x_m", "position_error_m", "position_m"):
            self.assertNotIn(key, record)
        for bad, now in (
            (packet(), 100),
            (packet(seq=2, stamp=100.2, session="c"*32), 100.2),
            (packet(seq=2, stamp=100.2, token="c"*32), 100.2),
            (packet(seq=2, stamp=100.2), 101),
        ):
            with self.assertRaises(ValueError):
                tracker.snapshot(bad, now)
        self.assertEqual(tracker.snapshot(packet(seq=2, stamp=100.2), 100.2)["sequence"], 2)

    def test_monitor_does_not_publish_operational_data(self):
        live.invalidate(self.root, "starting", TOKEN, live.COMMISSIONING_MODE)
        (self.directory / "capture.enabled").write_text(TOKEN)
        now = time.time()
        (self.directory / "rgbd.bin").write_bytes(rgbd.encode(*pair(), SID, TOKEN, 1, now, SERIAL))
        (self.directory / "tracking.bin").write_bytes(packet(stamp=now))
        worker = Mock()
        worker.poll.return_value = None
        stop = Mock(side_effect=[False, True])
        with patch.object(live.clearance, "assess") as assess, patch.object(live, "publish_pair") as publish:
            clean = live.monitor(worker, self.directory, self.root, self.cfg, TOKEN,
                                 live.COMMISSIONING_MODE, stop, stationary_epoch=self.epoch)
            self.assertTrue(clean)
            assess.assert_not_called()
            publish.assert_not_called()
        for name in ("local_map", "localization", "depth_sweep"):
            info = json.loads((self.root / (name + ".json")).read_text())
            self.assertFalse(info["verified"])
            self.assertFalse(info["tracking_ok"])
            self.assertNotIn("states", info)
        info = json.loads((self.root / "mapping_status.json").read_text())
        self.assertTrue(info["camera_tracking"])
        self.assertFalse(info["obstacle_tripped_at_start"])
        feed = Mock(directory=self.directory, rgbd_serial=SERIAL, session=SID, error=None)
        for first_map in (True, False):
            self.assertFalse(native_clear(dict(code="F", native_session=TOKEN, first_map=first_map), feed, self.root))

    def test_real_sqlite_commit_only_after_clean_stop(self):
        def worker(argv, **kw):
            self.assertEqual(argv[3], "new")
            self.assertEqual(argv[6:], live.validate(self.cfg, live.COMMISSIONING_MODE))
            create(argv[2])
            self.assertFalse(self.normal_db.exists())
            proc = Mock()
            proc.poll.return_value = None
            proc.wait.return_value = 0
            return proc

        args = dict(mapping_confirmed=True, drives_isolated=True, token=TOKEN)
        with patch.object(live.subprocess, "Popen", side_effect=worker):
            with patch.object(live, "monitor", return_value=False):
                with self.assertRaisesRegex(ValueError, "discarded"):
                    live.run(self.worker, self.db, live.COMMISSIONING_MODE, **args)
            self.assertFalse(self.db.exists())
            self.status.return_value = (self.epoch[0], True)
            with patch.object(live, "monitor", return_value=True):
                receipt = live.run(self.worker, self.db, live.COMMISSIONING_MODE, **args)
        self.assertTrue(receipt["committed"])
        self.assertTrue(receipt["obstacle_tripped_at_start"])
        self.assertTrue(self.db.exists())
        self.assertFalse(self.normal_db.exists())
        self.assertFalse((self.directory / "capture.enabled").exists())
        info = json.loads((self.root / "mapping_status.json").read_text())
        self.assertTrue(info["closed"])
        self.assertFalse(info["execution_allowed"])
        self.assertFalse(info["localization_valid"])
        self.assertEqual(info["commissioning_database"], str(self.db))

    def test_motion_change_during_recording_discards_candidate(self):
        def worker(argv, **kw):
            create(argv[2])
            proc = Mock()
            proc.poll.return_value = None
            proc.wait.return_value = 0
            return proc

        def changed(*args, **kw):
            self.status.return_value = ("changed", False)
            return True

        with patch.object(live.subprocess, "Popen", side_effect=worker), patch.object(live, "monitor", side_effect=changed):
            with self.assertRaisesRegex(ValueError, "interrupted"):
                live.run(self.worker, self.db, live.COMMISSIONING_MODE,
                         mapping_confirmed=True, drives_isolated=True)
        self.assertFalse(self.db.exists())


class HermesCommissioning(unittest.TestCase):
    def setUp(self):
        self.fixture = default_tests.DefaultMode()
        self.fixture.setUp()
        self.addCleanup(self.fixture.doCleanups)
        self.fixture.cfg["position_error_m"] = None
        self.fixture.cfg["sweep"]["floor_tolerance_m"] = None
        self.fixture.platform.update(platform_status())
        self.args = dict(self.fixture.confirm, commissioning=True, drives_isolated=True)

    def test_tool_creation_and_schema(self):
        f = self.fixture
        schema = f.handles["robot_mapping_create"]["schema"]["parameters"]
        self.assertIn("commissioning", schema["properties"])
        self.assertIn("drives_isolated", schema["properties"])
        self.assertIn("error", f.call("mapping_create", **f.confirm))
        self.assertIn("error", f.call("mapping_create", **dict(self.args, drives_isolated=False)))
        self.assertIn("error", f.call("mapping_create", **dict(self.args, commissioning="true")))
        f.launch.assert_not_called()
        f.platform["obstacle_tripped"] = True
        output = f.call("mapping_create", **self.args)
        self.assertEqual(output["requested"], live.COMMISSIONING_MODE)
        self.assertFalse(output["execution_allowed"])
        argv = f.launch.call_args.args[0]
        self.assertIn("--drives-isolated", argv)
        self.assertEqual(argv[4], str(live.commissioning_database(f.root, "warehouse")))
        self.assertIn("error", f.call("mapping_extend", **self.args))

    def test_saved_commissioning_not_operational_map(self):
        f = self.fixture
        db = live.commissioning_database(f.root, "warehouse")
        db.parent.mkdir()
        create(db)
        result = f.call("mapping_status")
        self.assertEqual(result["map_state"], "missing")
        self.assertEqual(result["commissioning_map_state"], "recorded")
        self.assertEqual(result["commissioning_database"], str(db))
        self.assertFalse(result["localization_valid"])
        self.assertIn("error", f.call("mapping_start", park_confirmed=True))
        f.launch.assert_not_called()


if __name__ == "__main__":
    unittest.main()
