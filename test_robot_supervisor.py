"""No hardware, live systemd, Hermes process or network service needed."""

import json
import os
from pathlib import Path
import socket
import threading
import sqlite3
import subprocess
import sys
import tempfile
import time
import unittest
from unittest.mock import patch, Mock

import robot_supervisor as sup
import supervisor_observations as obs
from hermes_plugin import pi_supervisor as plugin

original_bridge = obs.bridge
original_systemctl = sup.systemctl


class TestSupervisor(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.p = Path(tmp.name)
        self.r = self.p / "runtime"
        self.r.mkdir()
        self.folder = self.r / "supervisor"
        self.enterContext(
            patch.dict(
                os.environ,
                HOME=str(self.p),
                ROVER_PROJECT_DIR=str(self.p),
                ROVER_RUNTIME_DIR=str(self.r),
            )
        )
        self.status = dict(
            msg="status",
            mode="MANUAL",
            drive_pending=False,
            metric_active=False,
            maintenance_mode=False,
            last_cmd="S",
            obstacle_tripped=False,
            scan_hold=None,
            motion_epoch="e",
        )
        self.depth = dict(msg="clearance", fresh=True, state="clear")
        self.calls = self.enterContext(
            patch.object(
                obs,
                "bridge",
                side_effect=lambda name: {"get_status": self.status, "check_clearance": self.depth}[
                    name
                ],
            )
        )
        self.enterContext(patch.object(obs, "host", return_value={"disk_free_mb": 2000}))
        self.system = self.enterContext(patch.object(sup, "systemctl", return_value="failed"))
        self.db = self.p / ".local/state/pl-farmbot-development/records.sqlite3"
        self.db.parent.mkdir(parents=True)
        self.conn = sqlite3.connect(self.db)
        self.addCleanup(self.conn.close)
        self.conn.executescript(
            """CREATE TABLE records (id TEXT PRIMARY KEY,kind TEXT,ts REAL,body TEXT);
        CREATE TABLE task_runs(id TEXT PRIMARY KEY,started REAL,finished REAL,result_id TEXT);"""
        )
        self.project("mission_state", dict(mission_status="completed", tasks=[]))
        self.project("battery_state", dict(soc_percent=82, last_reading_ts=time.time()))
        self.project(
            "navigation_config", dict(verified=True, footprint_radius_m=0.5, max_pose_error_m=0.1)
        )
        self.project(
            "localization_config", dict(verified=True, source="rtabmap", adapter="native", map_id="shed")
        )
        (self.p / "motion_events.jsonl").write_text(
            json.dumps(dict(event="watchdog_poll", valid_reply=True, ts=time.time())) + "\n"
        )
        t = time.time()
        common = dict(
            timestamp=t,
            map_id="shed",
            source="rtabmap",
            native_session="s",
            camera_session="c",
            verified=True,
            sequence=5,
            grid_timestamp=t,
        )
        self.loc = dict(**common, x_m=0, y_m=0, yaw_deg=10, position_error_m=0.04, tracking_ok=True)
        self.grid = dict(**common, resolution_m=0.2, origin_m=[0, 0], cells=[[0]])
        sup.save(self.r / "local_map.json", self.grid)
        sup.save(self.r / "localization.json", self.loc)
        self.app = self.boot()
        self.assertEqual(self.app.status, "READY_FOR_REVIEW")

    def boot(self, boot_id="one"):
        return sup.Supervisor(self.p, self.folder, boot_id)

    def project(self, name, data):
        sup.save(self.p / (name + ".json"), data)

    def call(self, name, **kwargs):
        reply = self.app.handle("robot_" + name, kwargs)
        self.assertFalse(reply["execution_authorized"])
        return reply["result"]

    def test_wake_idempotent_cold_restart_never_resumes(self):
        first = self.app.current["session"]
        self.assertTrue(self.call("wakeup")["health"]["location"]["valid"])
        self.assertEqual(first, self.app.current["session"])
        self.project(
            "mission_state",
            dict(mission_status="paused", tasks=[dict(id="water", status="pending")], current_index=0),
        )
        sup.save(self.r / "active_task_run.json", {"run_id": "abc"})
        self.app = self.boot("two")
        result = self.call("restore_context")
        self.assertEqual(first, result["previous"]["session"])
        self.assertEqual(result["current"]["current_task"]["id"], "water")
        self.assertEqual(result["current"]["active_run_id"], "abc")
        self.assertEqual(self.app.status, "HOLD")
        self.assertFalse(result["resume"])
        self.assertTrue((self.r / "active_task_run.json").exists())
        self.assertEqual(self.call("select_next_task")["task"]["issue"], "interrupted")
        self.system.assert_not_called()

    def test_idle_survives_service_restart_but_not_power_cycle(self):
        self.assertTrue(self.call("sleep")["idle"])
        self.app = self.boot()
        self.assertEqual(self.app.status, "SLEEPING")
        self.assertIsNone(self.call("select_next_task")["task"])
        self.assertEqual(self.call("daily_plan")["items"], [])
        self.call("wakeup")
        self.assertEqual(self.app.status, "READY_FOR_REVIEW")
        self.call("sleep")
        self.assertEqual(self.boot("new").status, "READY_FOR_REVIEW")

    def test_running_job_even_without_marker(self):
        (self.r / "task_runs").mkdir()
        sup.save(self.r / "task_runs/a.json", dict(run_id="a", state="running", dry_run=False))
        with self.assertRaises(ValueError):
            self.call("sleep")
        self.assertTrue(self.call("restore_context")["current"]["review_required"])

    def test_bad_state_never_silently_reset(self):
        self.app.file.write_text("{")
        with self.assertRaises(ValueError):
            self.boot()

    def test_stale_pose_grid_tracking_mismatch(self):
        for change in (
            dict(timestamp=time.time() - 2),
            dict(map_id="barn"),
            dict(camera_session="old"),
            dict(tracking_ok=False),
            dict(sequence=2),
            dict(position_error_m=1),
            dict(verified=False),
            dict(x_m=True),
        ):
            with self.subTest(change=change):
                sup.save(self.r / "localization.json", {**self.loc, **change})
                reply = self.call("where_am_i")
                self.assertFalse(reply["valid"])
                self.assertNotIn("x_m", reply)

    def test_gnss_frame(self):
        self.project("localization_config", dict(verified=True, source="gnss_vo", map_id="field"))
        pose = dict(
            source="gnss_vo",
            map_id="field",
            verified=True,
            timestamp=time.time(),
            x_m=3,
            y_m=1,
            yaw_deg=22,
            position_error_m=0.1,
            tracking_ok=True,
        )
        sup.save(self.r / "localization.json", pose)
        self.assertEqual(self.call("where_am_i")["map_id"], "field")
        sup.save(self.r / "localization.json", dict(pose, timestamp=time.time() + 10))
        self.assertFalse(self.call("where_am_i")["valid"])

    def test_missing_stale_future_and_low_battery(self):
        for ts, soc, issue in [
            (0, 100, "battery"),
            (time.time() + 4, 94, "battery"),
            (time.time(), True, "battery"),
            (time.time(), 20, "reserve"),
        ]:
            self.project("battery_state", dict(last_reading_ts=ts, soc_percent=soc))
            self.assertIn(issue, self.call("self_check")["faults"])
        self.status.clear()
        self.depth.clear()
        (self.p / "motion_events.jsonl").unlink()
        (self.p / "mission_state.json").write_text("[]")
        findings = self.call("diagnose")["findings"]
        self.assertTrue(
            {"platform", "depth", "watchdog", "context"}.issubset({x["issue"] for x in findings})
        )

    def test_daily_order_and_fault_override(self):
        self.project(
            "supervisor_schedule",
            {
                "tasks": [
                    dict(title="A"),
                    dict(title="B", priority=1),
                    dict(title="C", date="2001-01-01"),
                ]
            },
        )
        self.assertEqual([x["title"] for x in self.call("daily_plan")["items"]], ["B", "A"])
        self.assertEqual(self.call("select_next_task")["task"]["title"], "B")
        self.status["obstacle_tripped"] = True
        self.assertEqual(self.call("select_next_task")["task"]["issue"], "obstacle")
        self.project("supervisor_schedule", {"tasks": [{"command": "move"}]})
        self.assertIn("schedule", self.call("self_check")["faults"])

    def test_history_and_deduplicated_proposal(self):
        self.conn.executemany(
            "INSERT INTO records VALUES(?,?,?,?)",
            [
                (str(i), kind, i, '{"category":"motion"}')
                for i, kind in enumerate((*obs.KINDS, obs.KINDS[0]))
            ],
        )
        self.conn.execute("INSERT INTO task_runs VALUES('open',1,NULL,NULL)")
        self.conn.commit()
        review = self.call("review_experience")
        self.assertEqual((review["failures"], review["successes"], review["lessons"]), (2, 1, 1))
        result = self.call("self_improve")
        self.assertTrue(result["created"])
        self.app = self.boot()
        self.assertFalse(self.call("self_improve")["created"])
        restored = self.call("restore_context")
        self.assertEqual(restored["current"]["open_tasks"], ["open"])
        self.assertEqual(restored["proposals"], [result["proposal"]])
        self.assertEqual(self.conn.execute("SELECT count(*) FROM records").fetchone()[0], 4)
        self.system.assert_not_called()

    def permit(self, age=0):
        preview = self.call("recover_service", service="telemetry")["preview"]
        sup.save(self.app.permit, dict(timestamp=time.time() - age, preview=preview))

    def test_recovery_needs_distinct_fresh_permit(self):
        for how in ("missing", "expired", "changed_epoch", "other_service"):
            if how != "missing":
                self.permit(60 if how == "expired" else 0)
            if how == "changed_epoch":
                self.status["motion_epoch"] = "new"
            with self.assertRaises(ValueError):
                self.call(
                    "recover_service",
                    service="memory_sync" if how == "other_service" else "telemetry",
                    execute=True,
                )
        self.assertFalse(any(c.args[0] == "restart" for c in self.system.call_args_list))

    def test_idle_lease_and_action_lock(self):
        self.permit()
        with sup.lock(self.r / "action.lock"), self.assertRaises(ValueError):
            self.call("recover_service", service="telemetry", execute=True)
        sup.save(self.r / "control.json", {})
        with self.assertRaises(ValueError):
            self.call("recover_service", service="telemetry", execute=True)
        (self.r / "control.json").unlink()
        for k, v in [
            ("metric_active", True),
            ("drive_pending", True),
            ("obstacle_tripped", True),
            ("last_cmd", "F"),
            ("mode", "AUTO"),
            ("maintenance_mode", True),
            ("scan_hold", "x"),
        ]:
            with patch.dict(self.status, {k: v}), self.assertRaises(ValueError):
                self.call("recover_service", service="telemetry", execute=True)
        self.assertFalse(any(c.args[0] == "restart" for c in self.system.call_args_list))

    def test_restart_failed_only_permit_consumed_and_cooldown(self):
        self.system.return_value = "active"
        with self.assertRaises(ValueError):
            self.call("recover_service", service="telemetry")
        self.system.return_value = "failed"
        self.permit()
        self.system.side_effect = ["failed", "", "active", "failed"]
        self.assertTrue(self.call("recover_service", service="telemetry", execute=True)["restarted"])
        self.assertFalse(self.app.permit.exists())
        self.app = self.boot()
        with self.assertRaisesRegex(ValueError, "cooldown"):
            self.call("recover_service", service="telemetry", execute=True)
        self.assertEqual(sum(c.args[0] == "restart" for c in self.system.call_args_list), 1)

    def test_bad_requests_rejected(self):
        for line in [
            b"{}",
            b"[]\n",
            b"null\n",
            b'["robot_sleep",{"force":true}]\n',
            b'["platform_drive",{}]\n',
            b'["robot_recover_service",{"service":"pl.service"}]\n',
            b'["robot_recover_service",{"service":"telemetry","execute":1}]\n',
        ]:
            self.assertIn("error", json.loads(sup.respond(self.app, line)))
        self.system.assert_not_called()

    def test_registration(self):
        ctx = Mock()
        plugin.register(ctx)
        schemas = [c.kwargs["schema"] for c in ctx.register_tool.call_args_list]
        self.assertEqual(len(schemas), 11)
        manifest = Path(plugin.__file__).with_name("plugin.yaml").read_text()
        self.assertEqual(
            set(plugin.DESCRIPTIONS),
            {l.strip()[2:] for l in manifest.splitlines() if l.startswith("  - ")},
        )
        self.assertTrue(all(s["parameters"]["additionalProperties"] is False for s in schemas))

    def test_bridge_commands_hardcoded(self):
        with self.assertRaises(ValueError):
            original_bridge("drive")

    def test_hermes_exchange_all_tools(self):
        def exchange(name, args):
            client, server = socket.socketpair()
            worker = threading.Thread(target=sup.serve_client, args=(self.app, server))
            worker.start()
            with client:
                client.settimeout(3)
                result = plugin.exchange(client, name, args)
            worker.join(3)
            self.assertFalse(worker.is_alive())
            return result

        with patch.object(plugin, "request", side_effect=exchange):
            ctx = Mock()
            plugin.register(ctx)
            for c in ctx.register_tool.call_args_list:
                name = c.kwargs["name"]
                args = {"service": "telemetry"} if name == plugin.RECOVERY else {}
                result = json.loads(c.kwargs["handler"](args))
                self.assertIn("result", result, name)
                self.assertFalse(result["execution_authorized"])
        self.assertEqual(self.app.status, "SLEEPING")

    def test_real_daemon_and_hermes_socket(self):
        try:
            with socket.socket(socket.AF_UNIX):
                pass
        except PermissionError:
            self.skipTest("Host disallows Unix listener creation")

        script = """import robot_supervisor as s
s.obs.bridge=lambda name: {}
s.main()
"""
        proc = subprocess.Popen([sys.executable, "-c", script, "serve"], cwd=Path(sup.__file__).parent)
        try:
            sock = self.folder / "control.sock"
            deadline = time.monotonic() + 8
            while not sock.exists() and time.monotonic() < deadline and proc.poll() is None:
                time.sleep(0.04)
            self.assertTrue(sock.exists())
            self.assertEqual(sock.stat().st_mode & 0o777, 0o600)
            ctx = Mock()
            plugin.register(ctx)
            handlers = {c.kwargs["name"]: c.kwargs["handler"] for c in ctx.register_tool.call_args_list}
            for name, handler in handlers.items():
                with self.subTest(tool=name):
                    reply = json.loads(handler({}))
                    self.assertFalse(reply["execution_authorized"])
                    if name in ("robot_sleep", "robot_recover_service"):
                        self.assertIn("error", reply)
                    else:
                        self.assertEqual(reply["status"], "HOLD")
            self.assertEqual(
                json.loads(handlers["robot_self_check"]({}))["result"]["arm"],
                "unknown_check_with_rover_control",
            )
        finally:
            proc.terminate()
            proc.wait(5)
        self.assertIn("error", plugin.request("robot_self_check", {}))

    def test_restart_timeout_remains_recorded(self):
        self.permit()
        self.system.side_effect = ["failed", subprocess.TimeoutExpired("systemctl", 3)]
        payload = b'["robot_recover_service",{"service":"telemetry","execute":true}]\n'
        self.assertIn("error", json.loads(sup.respond(self.app, payload)))
        self.assertFalse(self.app.permit.exists())
        self.assertEqual(self.boot().data["recovery"]["telemetry"]["outcome"], "unknown")

    def test_absent_or_damaged_history_prevents_recovery(self):
        self.app.db = self.p / "missing"
        with self.assertRaises(ValueError):
            self.call("recover_service", service="memory_sync")
        self.assertFalse(self.app.db.exists())
        self.app.db.write_bytes(b"corrupt database")
        self.assertIn("context", self.call("self_check")["faults"])

    def test_systemd_fixed_units_no_shell(self):
        with patch.object(subprocess, "run", return_value=Mock(stdout="active\n")) as run:
            self.assertEqual(original_systemctl("state", "telemetry"), "active")
            self.assertEqual(
                run.call_args.args[0],
                [
                    "/usr/bin/systemctl",
                    "--user",
                    "show",
                    "--property=ActiveState",
                    "--value",
                    "robot-telemetry.service",
                ],
            )
            self.assertFalse(run.call_args.kwargs.get("shell", False))


if __name__ == "__main__":
    unittest.main()
