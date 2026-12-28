"""Real SQLite snapshots and Hermes handlers, fake camera/RTAB-Map processes."""

from contextlib import closing
import json
from pathlib import Path
import shutil
import sqlite3
import struct
import subprocess
import tempfile
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch, Mock

from mapping import live, sessions
from test_native_mapping import config
from test_task_tools import ops, register, adv
from rover_control import autonomy_tools as tools


def create(path):
    with closing(sqlite3.connect(path)) as db, db:
        db.executescript("""
        CREATE TABLE Admin(version TEXT);
        CREATE TABLE Node(id INTEGER PRIMARY KEY, map_id INTEGER, stamp FLOAT, pose BLOB);
        CREATE TABLE Link(from_id INTEGER, to_id INTEGER, type INTEGER, transform BLOB);
        CREATE TABLE Data(id INTEGER PRIMARY KEY);
        INSERT INTO Node VALUES(1,0,10.0,zeroblob(48));
        """)


def append(path, kind=1):
    with closing(sqlite3.connect(path)) as db, db:
        db.execute("INSERT INTO Node VALUES(2,1,100,zeroblob(48))")
        if kind is not None:
            db.execute(
                "INSERT INTO Link VALUES(2,1,?,?)",
                (kind, struct.pack("<12f", 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0)),
            )


class Sessions(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.folder = self.root / "rtabmap"
        self.folder.mkdir()
        self.db = self.folder / "warehouse.db"
        create(self.db)
        self.before = self.db.read_bytes()
        self.handles = {}
        register(NS(register_tool=lambda **kw: self.handles.update({kw["name"]: kw["handler"]})))
        fixture = patch.object(ops, "ROOT", self.root)
        fixture.start()
        self.addCleanup(fixture.stop)

    def call(self, tool, **args):
        return json.loads(self.handles["robot_mapping_" + tool](args))

    def test_manifest_handlers_and_sessions(self):
        manifest = (Path(__file__).parent / "hermes_plugin/rover_control/plugin.yaml").read_text()
        for action in "extend merge backup restore sessions changes".split():
            name = "robot_mapping_" + action
            self.assertIn("  - " + name + "\n", manifest)
            self.assertTrue(callable(self.handles[name]))
        append(self.db)
        report = self.call("sessions", name="warehouse")
        self.assertTrue(report["connected"])
        self.assertEqual(report["session_links"], [[0, 1, 1]])
        self.assertEqual([s["session_id"] for s in report["sessions"]], [0, 1])

    def test_backup_and_restore_no_overwrite(self):
        self.assertTrue(self.call("backup", name="warehouse", archive="day1")["saved"])
        append(self.db)
        self.assertIn("error", self.call("restore", archive="day1", name="warehouse"))
        self.assertTrue(self.call("restore", archive="day1", name="recovered")["restored"])
        self.assertEqual(len(self.call("sessions", name="recovered")["sessions"]), 1)
        self.assertEqual(len(self.call("sessions", name="warehouse")["sessions"]), 2)
        self.assertIn("error", self.call("backup", name="warehouse", archive="day1"))

    def test_contention_and_lease(self):
        with sessions.exclusive(self.root):
            self.assertIn("error", self.call("backup", name="warehouse", archive="old"))
            self.assertIn("error", self.call("sessions", name="warehouse"))
        token = ops.acquire("unit")["control_token"]
        self.assertIn("error", self.call("backup", name="warehouse", archive="old"))
        self.assertTrue(
            self.call("backup", name="warehouse", archive="old", control_token=token)["saved"]
        )

    def test_links_sidecars_and_traversal(self):
        (self.folder / "alias.db").symlink_to(self.db)
        for name in ["../warehouse", "alias", "bad;name"]:
            self.assertIn("error", self.call("sessions", name=name))
        (self.folder / "warehouse.db-wal").touch()
        self.assertIn("error", self.call("backup", name="warehouse", archive="old"))
        self.assertFalse((self.folder / "old.db").exists())

    def test_extend_unknown_or_unlinked(self):
        for kind in [None, 0, 2, 5]:
            with self.assertRaises(ValueError):
                with sessions.extension(self.db) as (temp, _):
                    append(temp, kind)
            self.assertEqual(self.db.read_bytes(), self.before)

    def test_reject_changed_old_nodes(self):
        with self.assertRaisesRegex(ValueError, "original nodes"):
            with sessions.extension(self.db) as (temp, _):
                append(temp)
                with closing(sqlite3.connect(temp)) as db, db:
                    db.execute("UPDATE Node SET pose=NULL WHERE id=1")
        self.assertEqual(self.db.read_bytes(), self.before)

    def test_reject_invalid_transform(self):
        with self.assertRaisesRegex(ValueError, "invalid session transform"):
            with sessions.extension(self.db) as (temp, _):
                append(temp)
                with closing(sqlite3.connect(temp)) as db, db:
                    db.execute("UPDATE Link SET transform=zeroblob(48)")
        self.assertEqual(self.db.read_bytes(), self.before)

    def test_external_update_wins(self):
        with self.assertRaisesRegex(ValueError, "original database changed"):
            with sessions.extension(self.db) as (temp, _):
                append(temp)
                with closing(sqlite3.connect(self.db)) as db, db:
                    db.execute("UPDATE Node SET stamp=56 WHERE id=1")
        self.assertEqual(sessions.connected(self.db)[0]["last_stamp"], 56)

    def test_interrupted_copy(self):
        with patch.object(sessions, "install", side_effect=OSError("disk full")):
            self.assertIn("error", self.call("backup", name="warehouse", archive="old"))
        self.assertEqual(list(self.folder.iterdir()), [self.db])

    def supervise(self, stop, code=0):
        def fake_start(argv, **kwargs):
            self.assertEqual(argv[3], "extend")
            self.assertNotEqual(argv[2], self.db)
            append(argv[2])
            proc = Mock()
            proc.poll.return_value = None
            proc.wait.return_value = code
            return proc

        with patch.object(live, "read_config", return_value=config()), patch.object(
            live, "runtime", return_value=self.root
        ), patch.object(live, "runtime_dir", return_value=self.root), patch.object(
            subprocess, "Popen", side_effect=fake_start
        ), patch.object(
            live, "monitor", side_effect=lambda *_: stop()
        ):
            return live.run("worker", self.db, "extend", mapping_confirmed=True)

    def test_extension_success_and_closed_receipt(self):
        result = self.supervise(lambda: True)
        self.assertTrue(result["committed"])
        self.assertEqual(len(sessions.connected(self.db)), 2)
        self.assertEqual(len(sessions.connected(self.folder / (result["archive"] + ".db"))), 1)
        with patch.object(tools.time, "time", return_value=1e12):
            status = self.call("status")
        self.assertTrue(status["committed"])
        self.assertFalse(status["localization_valid"])
        self.assertFalse(status["execution_allowed"])

    def test_worker_failure_interruption_or_missing_match(self):
        def interrupt():
            raise KeyboardInterrupt()

        for stop, code, exc in [
            (interrupt, 0, KeyboardInterrupt),
            (lambda: False, 0, ValueError),
            (lambda: True, 1, RuntimeError),
        ]:
            with self.assertRaises(exc):
                self.supervise(stop, code)
            self.assertFalse(self.call("status")["committed"])
            self.assertEqual(self.db.read_bytes(), self.before)
            self.assertFalse((self.root / "capture.enabled").exists())

    def test_extension_gates_and_dispatch(self):
        args = dict(name="warehouse", park_confirmed=True, mapping_confirmed=True)
        worker = self.root / "build/mapping/pl_rgbd_worker"
        worker.parent.mkdir(parents=True)
        worker.touch()
        cfg = config()
        status = dict(mode="MANUAL", native_rgbd=True, last_cmd="S", maintenance_mode=False)
        with patch.object(adv, "PROJECT", self.root), patch.object(
            tools, "read_project", return_value=cfg
        ), patch.object(tools, "bridge", return_value=status), patch.object(
            live, "runtime_dir", return_value=self.root
        ), patch.object(
            subprocess, "Popen"
        ) as start:
            cfg["verified"] = True
            self.assertIn("error", self.call("extend", **args))
            cfg["verified"] = False
            status["last_cmd"] = "F"
            self.assertIn("error", self.call("extend", **args))
            status["last_cmd"] = "S"
            self.assertIn(
                "error",
                self.call("extend", name="warehouse", park_confirmed="yes", mapping_confirmed=True),
            )
            start.assert_not_called()
            request = self.call("extend", **args)
            self.assertEqual(request["requested"], "extend")
            self.assertEqual(request["native_session"], start.call_args.args[0][-1])
            self.assertEqual(start.call_args.args[0][3], "extend")

    def test_merge_uses_copies_and_rejects_no_match(self):
        incoming = self.folder / "incoming.db"
        create(incoming)
        args = dict(name="warehouse", incoming="incoming", output="both")

        def reprocess(argv, cwd, **kwargs):
            self.assertEqual(argv[:2], ["rtabmap-reprocess", "-a"])
            self.assertEqual(argv[-2], "base.db;incoming.db")
            self.assertNotEqual(cwd, self.folder)
            shutil.copyfile(cwd / "base.db", cwd / argv[-1])
            append(cwd / argv[-1], link)

        with patch.object(subprocess, "run", side_effect=reprocess):
            link = None
            self.assertIn("error", self.call("merge", **args))
            self.assertFalse((self.folder / "both.db").exists())
            link = 1
            self.assertEqual(self.call("merge", **args)["added"][0]["session_id"], 1)
            self.assertIn("error", self.call("merge", **args))
        self.assertEqual(self.db.read_bytes(), self.before)
        self.assertEqual(incoming.read_bytes(), self.before)

    def test_change_report_offsets_unknown_and_occupied(self):
        append(self.db)

        def export(argv, cwd, **kwargs):
            self.assertEqual(argv[1:], ["--changes", "map.db", "1"])
            (cwd / "previous.grid").write_bytes(
                b"PLGRID1 5 1 0.5 -1 0\n" + bytes([0, 0, 100, 255, 100])
            )
            (cwd / "current.grid").write_bytes(
                b"PLGRID1 5 1 0.5 -0.5 0\n" + bytes([100, 0, 0, 255, 0])
            )

        with patch.object(subprocess, "run", side_effect=export) as run:
            for bad in [0, True, -1, 2]:
                self.assertIn("error", self.call("changes", name="warehouse", session_id=bad))
            run.assert_not_called()
            result = self.call("changes", name="warehouse")
        self.assertEqual(result["overlap_cells"], 2)
        self.assertEqual(result["became_free"]["area_m2"], 0.25)
        self.assertEqual(result["became_occupied"]["sample_xy_m"], [[-0.25, 0.25]])
        self.assertEqual(result["newly_observed"]["cells"], 2)

    def test_reject_corrupt_grids(self):
        data = self.root / "grid"
        for body in [b"", b"\x01", b"\x00\xff"]:
            data.write_bytes(b"PLGRID1 1 1 0.5 0 0\n" + body)
            with self.assertRaises(ValueError):
                sessions.read_grid(data)
