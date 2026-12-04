"""Hardware-free concurrency, HTTP integration, and validation tests."""
import ast
import importlib.util
import json
import queue
import sys
import types
from pathlib import Path
import threading
import time
import unittest
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from unittest.mock import patch

from arm_service import ArmService, V8Backend, ActionCancelled, dispatch_arm

ROOT = Path(__file__).parent


def load_file(name, relative):
    spec = importlib.util.spec_from_file_location(name, ROOT / relative)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class FakeBackend:
    def __init__(self, blocked=False, result=None, error=None):
        self.entered = threading.Event()
        self.release = threading.Event()
        if not blocked:
            self.release.set()
        self.calls = []
        self.stop_calls = 0
        self.result = result if result is not None else {"msg": "robot_pos", "j": [0] * 9}
        self.error = error
        self.closed = False

    def execute(self, cmd, args, cancel):
        self.calls.append((cmd, args))
        self.entered.set()
        if not self.release.wait(3):
            raise TimeoutError("test worker not released")
        if self.error:
            raise self.error
        return self.result

    def stop(self):
        self.stop_calls += 1
        return True

    def close(self):
        self.closed = True


def finish(service, action_id):
    deadline = time.monotonic() + 3
    while time.monotonic() < deadline:
        result = service.action(action_id)
        if result.get("state") in ("completed", "failed", "cancelled"):
            return result
        time.sleep(0.005)
    raise AssertionError("action did not finish")


class ServiceTests(unittest.TestCase):
    def test_slow_command_returns_immediately_and_rejects_conflict(self):
        backend = FakeBackend(blocked=True)
        service = ArmService(backend)
        result = service.submit("arm_move_joints", {"joints": [0] * 6}, "first")
        self.assertEqual(result["state"], "accepted")
        self.assertTrue(backend.entered.wait(1))
        conflict = service.submit("arm_get_pose")
        self.assertEqual(conflict["error"], "arm busy")
        self.assertEqual(conflict["active_action_id"], result["action_id"])
        backend.release.set()
        self.assertEqual(finish(service, result["action_id"])["state"], "completed")
        self.assertEqual(len(backend.calls), 1)

    def test_concurrent_requests_have_one_owner(self):
        backend = FakeBackend(blocked=True)
        service = ArmService(backend)
        barrier = threading.Barrier(8)
        replies = []
        def submit():
            barrier.wait()
            replies.append(service.submit("arm_get_pose"))
        threads = [threading.Thread(target=submit) for _ in range(8)]
        for thread in threads:
            thread.start()
        for thread in threads:
            thread.join(1)
        self.assertEqual(sum("action_id" in r for r in replies), 1)
        backend.release.set()
        finish(service, next(r["action_id"] for r in replies if "action_id" in r))

    def test_retry_does_not_duplicate_motion(self):
        backend = FakeBackend(blocked=True)
        service = ArmService(backend)
        first = service.submit("arm_move_joints", {"joints": [0] * 6}, "retry")
        same = service.submit("arm_move_joints", {"joints": [0] * 6}, "retry")
        self.assertEqual(first["action_id"], same["action_id"])
        other = service.submit("arm_move_joints", {"joints": [1] * 6}, "retry")
        self.assertIn("different arguments", other["error"])
        backend.release.set()
        finish(service, first["action_id"])
        self.assertEqual(service.submit("arm_move_joints", {"joints": [0] * 6}, "retry")["state"], "completed")
        self.assertEqual(len(backend.calls), 1)

    def test_stop_bypasses_worker_and_does_not_claim_physical_stop(self):
        backend = FakeBackend(blocked=True)
        service = ArmService(backend)
        action = service.submit("arm_home")
        self.assertTrue(backend.entered.wait(1))
        stop = service.stop()
        self.assertEqual(backend.stop_calls, 1)
        self.assertFalse(stop["physical_stop_confirmed"])
        self.assertEqual(service.action(action["action_id"])["state"], "stop_requested")
        self.assertIn("inhibited", service.submit("arm_get_pose")["error"])
        backend.release.set()
        result = finish(service, action["action_id"])
        self.assertEqual(result["state"], "cancelled")
        self.assertFalse(result["physical_completion_verified"])
        self.assertTrue(service.status()["inhibited"])

    def test_fault_inhibits_new_commands(self):
        service = ArmService(FakeBackend(error=TimeoutError("no reply")))
        action = service.submit("arm_get_pose")
        self.assertEqual(finish(service, action["action_id"])["state"], "failed")
        self.assertTrue(service.status()["inhibited"])
        self.assertIn("inhibited", service.submit("arm_home")["error"])

    def test_validation_before_hardware_access(self):
        backend = FakeBackend()
        service = ArmService(backend)
        cases = [
            ("arm_move_joints", {"joints": [float("nan")] * 6}),
            ("arm_move_joints", {"joints": [999] * 6}),
            ("arm_move_joints", {"joints": [True] * 6}),
            ("arm_move_joints", {"joints": [0] * 6, "speed": 0}),
            ("arm_move_cartesian", {"x": float("inf")}),
            ("arm_move_ext_axes", {}),
            ("arm_move_ext_axes", {"j9": 501}),
            ("arm_home", {"include_ext_axes": "false"}),
            ("arm_home_ordered", {"joints": [1.5]}),
            ("arm_home_joints", {"joints": [1, 2]}),
            ("arm_get_pose", {"unexpected": 1}),
        ]
        for cmd, args in cases:
            with self.subTest(cmd=cmd, args=args):
                self.assertEqual(service.submit(cmd, args)["msg"], "error")
        self.assertEqual(backend.calls, [])

    def test_missing_limits_fail_closed(self):
        backend = FakeBackend()
        service = ArmService(backend, defaults_path=ROOT / "no-such-limits.json")
        self.assertEqual(service.submit("arm_move_joints", {"joints": [0] * 6})["msg"], "error")
        self.assertEqual(backend.calls, [])

    def test_bounded_history_and_restart_unknown(self):
        service = ArmService(FakeBackend(), history_limit=1)
        first = service.submit("arm_get_pose", request_id="old-key")
        finish(service, first["action_id"])
        second = service.submit("arm_get_pose")
        finish(service, second["action_id"])
        self.assertIn("unknown/expired", service.action(first["action_id"])["error"])
        self.assertIn("refusing replay", service.submit("arm_get_pose", request_id="old-key")["error"])
        self.assertIn("unknown/expired", ArmService(FakeBackend()).action(second["action_id"])["error"])

    def test_shutdown_does_not_close_port_under_worker(self):
        backend = FakeBackend(blocked=True)
        service = ArmService(backend)
        action = service.submit("arm_get_pose")
        self.assertTrue(backend.entered.wait(1))
        service.close()
        self.assertFalse(backend.closed)
        backend.release.set()
        finish(service, action["action_id"])
        service.close()
        self.assertTrue(backend.closed)


class BackendTests(unittest.TestCase):
    def test_stop_does_not_connect_unused_devices(self):
        backend = V8Backend()
        self.assertFalse(backend.stop())
        self.assertIsNone(backend.arm)
        with self.assertRaises(ActionCancelled):
            backend.execute("arm_get_pose", {}, threading.Event())

    def test_partial_external_move_preserves_live_other_axes(self):
        class Arm:
            def get_ext_axes(self):
                return [10, 20, 30]
            def move_ext_axes(self, *positions, speed):
                self.positions = positions
                return {"msg": "robot_pos"}
        backend = V8Backend()
        backend.arm = Arm()
        backend.execute("arm_move_ext_axes", {"j9": 40, "speed": 25}, threading.Event())
        self.assertEqual(backend.arm.positions, (10, 20, 40))

    def test_missing_position_never_becomes_zero_target(self):
        class Arm:
            def get_ext_axes(self):
                return None
            def move_ext_axes(self, *args, **kw):
                raise AssertionError("must not move")
        backend = V8Backend()
        backend.arm = Arm()
        with self.assertRaises(TimeoutError):
            backend.execute("arm_move_ext_axes", {"j9": 1, "speed": 25}, threading.Event())

    def test_homing_stage_fault_propagates(self):
        class Arm:
            def home_robot(self, include_ext_axes):
                return [{"stage": "home_j9", "reply": {"msg": "error"}}]
        backend = V8Backend()
        backend.arm = Arm()
        with self.assertRaises(RuntimeError):
            backend.execute("arm_home", {"include_ext_axes": True}, threading.Event())


class ManagedSerialTests(unittest.TestCase):
    def setUp(self):
        self.ports = []
        self.homing_started = threading.Event()
        self.joints = [0] * 9
        outer = self
        class Serial:
            def __init__(self, *args, **kwargs):
                self.commands = []
                self.replies = queue.Queue()
                self.is_open = True
                self.options = kwargs
                outer.ports.append(self)
            def reset_input_buffer(self):
                pass
            def write(self, data):
                command = json.loads(data)
                self.commands.append(command)
                if command["cmd"] == "calibrate":
                    outer.homing_started.set()
                else:
                    self.replies.put(json.dumps({"msg": "robot_pos", "j": outer.joints,
                        "pose": [1, 2, 3, 4, 5, 6]}).encode() + b"\n")
            def flush(self):
                pass
            def readline(self):
                try:
                    return self.replies.get(timeout=0.02)
                except queue.Empty:
                    return b""
            def close(self):
                self.is_open = False
        fake_serial = types.ModuleType("serial")
        fake_serial.Serial = Serial
        self.patch = patch.dict(sys.modules, {"serial": fake_serial})
        self.patch.start()
        self.service = ArmService(V8Backend())

    def tearDown(self):
        self.service.close()
        self.patch.stop()

    def test_one_connection_reused_across_actions(self):
        for cmd in ("arm_get_pose", "arm_get_joints"):
            action = self.service.submit(cmd)
            self.assertEqual(finish(self.service, action["action_id"])["state"], "completed")
        self.assertEqual(len(self.ports), 1)
        self.assertTrue(self.ports[0].options.get("exclusive"))

    def test_stop_prevents_next_homing_stage_on_real_client_path(self):
        action = self.service.submit("arm_home")
        self.assertTrue(self.homing_started.wait(1))
        stop = self.service.stop()
        self.assertTrue(stop["arm_stop_sent"])
        self.assertEqual(finish(self.service, action["action_id"])["state"], "cancelled")
        commands = [c["cmd"] for c in self.ports[0].commands]
        self.assertEqual(commands, ["calibrate", "stop"])

    def test_joint_move_cannot_zero_unread_external_axes(self):
        self.joints = [0] * 6
        action = self.service.submit("arm_move_joints", {"joints": [0] * 6})
        result = finish(self.service, action["action_id"])
        self.assertEqual(result["state"], "failed")
        self.assertIn("refusing to substitute zero", result["error"])
        self.assertEqual([c["cmd"] for c in self.ports[0].commands], ["get_position", "stop"])


class HTTPIntegrationTests(unittest.TestCase):
    def setUp(self):
        # Compile only production HTTP/dispatch functions. Do not import the
        # application's camera/GUI/serial startup code into a test process.
        tree = ast.parse((ROOT / "PL3.7.py").read_text())
        names = {"_handle_control_command", "_ControlHTTPHandler", "_ControlHTTPServer", "stop_all", "send", "stop"}
        nodes = [n for n in tree.body if isinstance(n, (ast.FunctionDef, ast.ClassDef)) and n.name in names]
        self.backend = FakeBackend(blocked=True)
        self.service = ArmService(self.backend)
        self.writes = []
        class Arduino:
            def write(inner, data):
                self.writes.append(data)
        self.env = dict(json=json, threading=threading, BaseHTTPRequestHandler=BaseHTTPRequestHandler,
            ThreadingHTTPServer=ThreadingHTTPServer, dispatch_arm=dispatch_arm, arm_service=self.service,
            MOTION_INHIBITED=threading.Event(), MODE="MANUAL", _base_write_lock=threading.RLock(),
            arduino=Arduino(), last_cmd=None)
        exec(compile(ast.Module(body=nodes, type_ignores=[]), "PL3.7.py", "exec"), self.env)
        self.server = self.env["_ControlHTTPServer"](("127.0.0.1", 0), self.env["_ControlHTTPHandler"])
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()
        self.tools = load_file("tools_under_test", "hermes_plugin/rover_control/tools.py")
        self.tools.BRIDGE_PORT = self.server.server_port

    def tearDown(self):
        self.backend.release.set()
        self.server.shutdown()
        self.server.server_close()
        self.thread.join(1)
        self.service.close()

    def test_tool_http_action_poll_and_stop(self):
        result = json.loads(self.tools.arm_move_joints({"joints": [0] * 6}))
        self.assertEqual(result["state"], "accepted")
        self.assertTrue(self.backend.entered.wait(1))
        status = json.loads(self.tools.arm_get_status({}))
        self.assertEqual(status["active_action_id"], result["action_id"])
        stopped = json.loads(self.tools.robot_stop({}))
        self.assertEqual(stopped["msg"], "stop_requested")
        self.assertFalse(stopped["physical_stop_confirmed"])
        self.assertIn(b"S\n", self.writes)
        self.assertIn(b"X\n", self.writes)
        self.env["send"]("F")
        self.assertNotIn(b"F\n", self.writes)
        self.backend.release.set()
        finish(self.service, result["action_id"])
        status = json.loads(self.tools.arm_get_action({"action_id": result["action_id"]}))
        self.assertEqual(status["state"], "cancelled")

    def test_invalid_json_shape_rejected(self):
        for doc in ([], {"cmd": []}, {"cmd": "arm_get_action", "action_id": []}):
            self.assertEqual(self.tools._bridge_call(doc)["msg"], "error")

    def test_transport_failure_preserves_retry_key_without_retrying(self):
        with patch.object(self.tools, "_bridge_call", side_effect=TimeoutError("network timeout")) as call:
            result = json.loads(self.tools.arm_move_joints({"joints": [0] * 6, "request_id": "known"}))
        self.assertEqual(call.call_count, 1)
        self.assertEqual(result["request_id"], "known")
        self.assertEqual(result["outcome"], "unknown")

    def test_robot_stop_attempts_arm_even_when_base_fails(self):
        self.env["stop"] = lambda: (_ for _ in ()).throw(OSError("USB unplugged"))
        result = self.env["stop_all"]()
        self.assertIn("error", result["wheels"])
        self.assertEqual(self.backend.stop_calls, 1)
        self.assertIn(b"X\n", self.writes)

    def test_all_schemas_have_handlers_without_serial_imports(self):
        schemas = load_file("schemas_under_test", "hermes_plugin/rover_control/schemas.py").TOOL_SCHEMAS
        for name in schemas:
            self.assertTrue(callable(getattr(self.tools, name)))
        self.assertFalse(hasattr(self.tools, "_arm"))
        self.assertFalse(hasattr(self.tools, "_nano"))


if __name__ == "__main__":
    unittest.main()
