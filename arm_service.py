"""Single-owner v8 arm service, hosted by PL3.7's existing HTTP process.

Importing this module does not import serial or connect hardware. All device
operations run on one worker. Stop writes bypass that worker but share its
write gate. A stop request is NOT confirmation of a physical stop.
"""
from collections import OrderedDict
from copy import deepcopy
import json
import math
import os
from pathlib import Path
import threading
import time
import uuid


class ActionCancelled(RuntimeError):
    pass


def number(value, name):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(f"{name} must be a finite number")
    return float(value)


class ArmService:
    COMMANDS = frozenset({
        "arm_get_pose", "arm_get_joints", "arm_get_ext_axes",
        "arm_move_joints", "arm_move_cartesian", "arm_move_ext_axes",
        "arm_home", "arm_home_ordered", "arm_home_joints",
        "arm_gripper_open", "arm_gripper_close",
    })

    def __init__(self, backend=None, defaults_path=None, history_limit=256):
        self.backend = backend if backend is not None else V8Backend()
        self.defaults_path = Path(defaults_path or Path(__file__).with_name("ar4_v8_defaults.json"))
        self.history_limit = max(1, history_limit)
        self._lock = threading.RLock()
        self._records = OrderedDict()
        self._requests = {}
        self._active = None
        self._cancel = threading.Event()
        self._latched = False
        self._closed = False
        self._worker = None
        self.instance_id = uuid.uuid4().hex

    def _validate(self, cmd, args):
        if not isinstance(args, dict):
            raise ValueError("args must be an object")
        args = deepcopy(args)
        allowed = {
            "arm_move_joints": {"joints", "speed"},
            "arm_move_cartesian": {"x", "y", "z", "rx", "ry", "rz", "speed"},
            "arm_move_ext_axes": {"j7", "j8", "j9", "speed"},
            "arm_home": {"include_ext_axes"},
            "arm_home_ordered": {"joints"}, "arm_home_joints": {"joints"},
        }.get(cmd, set())
        if set(args) - allowed:
            raise ValueError(f"unexpected arguments: {sorted(set(args) - allowed)}")
        if cmd.startswith("arm_move_"):
            args["speed"] = number(args.get("speed", 25), "speed")
            if not 1 <= args["speed"] <= 100:
                raise ValueError("speed must be between 1 and 100 percent")
        if cmd in ("arm_move_joints", "arm_move_ext_axes"):
            # Missing/bad limits fail closed; never silently skip validation.
            cfg = json.loads(self.defaults_path.read_text())
            if cmd == "arm_move_joints":
                values = args.get("joints")
                if not isinstance(values, list) or len(values) != 6:
                    raise ValueError("joints must have exactly six values")
                args["joints"] = [number(v, f"J{i}") for i, v in enumerate(values, 1)]
                for i, value in enumerate(args["joints"], 1):
                    lo = number(cfg[f"J{i}NegLim"], f"J{i}NegLim")
                    hi = number(cfg[f"J{i}PosLim"], f"J{i}PosLim")
                    if lo < 0 or hi < 0 or not -lo <= value <= hi:
                        raise ValueError(f"J{i} outside configured limits [-{lo}, {hi}]")
            else:
                if not any(k in args for k in ("j7", "j8", "j9")):
                    raise ValueError("at least one of j7/j8/j9 is required")
                for key in ("j7", "j8", "j9"):
                    if key in args:
                        args[key] = number(args[key], key)
                        hi = number(cfg["_ext_axis_config_ext_axis_command"]["payload"][key][0], key + " limit")
                        if not 0 <= args[key] <= hi:
                            raise ValueError(f"{key} outside configured limits [0, {hi}]")
        if cmd == "arm_move_cartesian":
            for key in ("x", "y", "z", "rx", "ry", "rz"):
                args[key] = number(args.get(key), key)
            if math.hypot(args["x"], args["y"], args["z"]) > 900:
                raise ValueError("Cartesian target exceeds the loose 900 mm reach bound")
        if cmd == "arm_home":
            value = args.get("include_ext_axes", True)
            if not isinstance(value, bool):
                raise ValueError("include_ext_axes must be boolean")
            args["include_ext_axes"] = value
        if cmd in ("arm_home_ordered", "arm_home_joints"):
            joints = args.get("joints")
            if not isinstance(joints, list) or not joints or any(
                type(j) is not int or not 1 <= j <= 9 for j in joints
            ):
                raise ValueError("joints must be a nonempty list of integers 1-9")
            args["joints"] = sorted(set(joints))
            if cmd == "arm_home_joints" and 1 in joints and 2 in joints:
                raise ValueError("J1/J2 combined homing is disabled on this digger; use arm_home_ordered")
        return args

    def submit(self, cmd, args=None, request_id=None):
        try:
            if cmd not in self.COMMANDS:
                raise ValueError(f"unsupported arm command {cmd!r}")
            args = self._validate(cmd, {} if args is None else args)
            if request_id is not None and (not isinstance(request_id, str) or not 1 <= len(request_id) <= 128):
                raise ValueError("request_id must be a string of 1-128 characters")
            signature = json.dumps([cmd, args], sort_keys=True, allow_nan=False)
            with self._lock:
                if request_id in self._requests:
                    action_id, previous = self._requests[request_id]
                    if previous != signature:
                        raise ValueError("request_id already used for different arguments")
                    if action_id not in self._records:
                        return {"msg": "error", "error": "request_id was already used; result expired, refusing replay", "action_id": action_id}
                    return deepcopy(self._records[action_id])
                if self._closed:
                    raise ValueError("arm service is closed")
                if self._latched:
                    raise ValueError("arm service inhibited after stop/fault; verify hardware and restart controller")
                if self._active is not None:
                    return {"msg": "error", "error": "arm busy", "active_action_id": self._active}
                while len(self._records) >= self.history_limit:
                    self._records.popitem(last=False)
                    # Keep request tombstones for this controller lifetime so
                    # an expired result never turns a retry into a second move.
                action_id = self.instance_id + ":" + uuid.uuid4().hex
                record = {"msg": "arm_action", "action_id": action_id, "command": cmd,
                          "state": "accepted", "request_id": request_id, "created_at": time.time(),
                          "physical_completion_verified": False}
                self._records[action_id] = record
                if request_id is not None:
                    self._requests[request_id] = (action_id, signature)
                self._active = action_id
                self._cancel = threading.Event()
                self._worker = threading.Thread(target=self._execute,
                    args=(action_id, cmd, args, self._cancel), daemon=True, name="arm-action")
                reply = deepcopy(record)
                self._worker.start()
                return reply
        except Exception as exc:
            return {"msg": "error", "error": str(exc)}

    def _execute(self, action_id, cmd, args, cancel):
        with self._lock:
            if not cancel.is_set():
                self._records[action_id]["state"] = "running"
        outcome = {}
        try:
            if cancel.is_set():
                raise ActionCancelled("stop requested before execution")
            result = self.backend.execute(cmd, args, cancel)
            if result is None or (isinstance(result, dict) and (result.get("msg") == "error" or "error" in result)):
                raise RuntimeError(f"device operation failed: {result}")
            outcome.update(state="completed", result=result)
        except Exception as exc:
            outcome.update(state="failed", error=str(exc))
            with self._lock:
                self._latched = True
            if not cancel.is_set():
                # A timeout does not establish that motors stopped. Attempt a
                # stop without replacing the failure or reopening ports.
                try:
                    outcome["fault_stop"] = {"arm_stop_sent": bool(self.backend.stop()), "physical_stop_confirmed": False}
                except Exception as stop_exc:
                    outcome["fault_stop"] = {"error": str(stop_exc), "physical_stop_confirmed": False}
        finally:
            with self._lock:
                if cancel.is_set():
                    outcome["state"] = "cancelled"
                outcome["finished_at"] = time.time()
                self._records[action_id].update(outcome)
                self._active = None

    def action(self, action_id):
        with self._lock:
            return deepcopy(self._records.get(action_id, {
                "msg": "error", "error": "unknown/expired action_id (or controller restarted); do not resubmit motion blindly"
            }))

    def status(self):
        with self._lock:
            return {"msg": "arm_status", "controller_instance_id": self.instance_id,
                    "backend": "v8_json", "active_action_id": self._active,
                    "inhibited": self._latched, "closed": self._closed,
                    "physical_stop_confirmed": False}

    def stop(self):
        # Never acquire the worker's execution lock or read from its serial port.
        with self._lock:
            self._latched = True
            self._cancel.set()
            active = self._active
            if active:
                self._records[active]["state"] = "stop_requested"
        try:
            sent = self.backend.stop()
            return {"msg": "stop_requested", "active_action_id": active,
                    "arm_stop_sent": bool(sent), "physical_stop_confirmed": False,
                    "inhibited": True}
        except Exception as exc:
            return {"msg": "error", "error": str(exc), "physical_stop_confirmed": False,
                    "inhibited": True, "active_action_id": active}

    def close(self):
        with self._lock:
            self._closed = True
        result = self.stop()
        if self._worker:
            self._worker.join(timeout=1)
        # Never disconnect a port underneath a still-running serial reader.
        if not self._worker or not self._worker.is_alive():
            self.backend.close()
        return result


class V8Backend:
    """Only constructed in the controller. Serial clients are lazy and exclusive.

    Normal replies mean firmware-level completion, not independent sensing.
    A timeout inhibits further use through ArmService until operator recovery.
    """
    def __init__(self):
        self.arm = None
        self.nano = None
        self._gate = threading.RLock()
        self._cancel = threading.Event()
        self._stopping = False

    def _check(self):
        if self._stopping or self._cancel.is_set():
            raise ActionCancelled("stop requested; further device commands suppressed")

    def _get_arm(self):
        if self.arm is None:
            import serial
            from ar4_v8_client import AR4RobotV8
            owner = self

            class ManagedArm(AR4RobotV8):
                def send_json(self, command_dict):
                    with owner._gate:
                        owner._check()
                        super().send_json(command_dict)

            with self._gate:
                self._check()
                arm = ManagedArm(port=os.environ.get("AR4_V8_PORT", "/dev/ttyACM0"),
                                 baudrate=int(os.environ.get("AR4_V8_BAUD", "115200")), timeout=0.2)
                arm.serial_connection = serial.Serial(arm.port, arm.baudrate, timeout=0.2,
                    write_timeout=1, **({"exclusive": True} if os.name == "posix" else {}))
                arm.serial_connection.reset_input_buffer()
                self.arm = arm
        return self.arm

    def _get_nano(self):
        if self.nano is None:
            import serial
            from ARrobots.ARrobot import ARNano
            owner = self

            class ManagedNano(ARNano):
                def send_json(self, command_dict):
                    with owner._gate:
                        owner._check()
                        super().send_json(command_dict)

                def read_response(self):
                    deadline = time.monotonic() + 10
                    while time.monotonic() < deadline:
                        owner._check()
                        line = self.serial_connection.readline().decode("utf-8").strip()
                        if line:
                            return line
                    raise TimeoutError("Nano did not reply within 10 seconds")

            with self._gate:
                self._check()
                port = os.environ.get("AR4_NANO_PORT")
                if not port:
                    raise ValueError("set AR4_NANO_PORT to the confirmed gripper device")
                nano = ManagedNano(port=port, baudrate=int(os.environ.get("AR4_NANO_BAUD", "9600")))
                nano.serial_connection = serial.Serial(port, nano.baudrate, timeout=0.2,
                    write_timeout=1, **({"exclusive": True} if os.name == "posix" else {}))
                self.nano = nano
            # Arduino reset settling happens outside the stop write gate.
            if self._cancel.wait(2):
                raise ActionCancelled("stop during Nano connection")
            self._check()
            nano.serial_connection.reset_input_buffer()
        return self.nano

    @staticmethod
    def _reply(result):
        if result is None:
            raise TimeoutError("no device completion response")
        if isinstance(result, dict) and (result.get("msg") == "error" or "error" in result):
            raise RuntimeError(f"device error: {result}")
        return result

    def execute(self, cmd, args, cancel):
        self._cancel = cancel
        self._check()
        if cmd in ("arm_gripper_open", "arm_gripper_close"):
            nano = self._get_nano()
            result = getattr(nano, cmd.removeprefix("arm_"))()
            return {"result": self._reply(result), "grasp_verified": False}
        arm = self._get_arm()
        self._check()
        if cmd == "arm_get_pose":
            return {"pose": self._reply(arm.get_pose())}
        if cmd == "arm_get_joints":
            return {"joints": self._reply(arm.get_joints())}
        if cmd == "arm_get_ext_axes":
            return {"ext_axes": self._reply(arm.get_ext_axes())}
        if cmd == "arm_move_joints":
            return self._reply(arm.move_joints(args["joints"], speed=args["speed"]))
        if cmd == "arm_move_cartesian":
            return self._reply(arm.move_cartesian(**args))
        if cmd == "arm_move_ext_axes":
            current = self._reply(arm.get_ext_axes())
            if not isinstance(current, (list, tuple)) or len(current) != 3:
                raise RuntimeError("invalid external-axis reading; cannot preserve omitted axes")
            positions = [number(args.get(f"j{i}", current[i-7]), f"j{i}") for i in (7, 8, 9)]
            return self._reply(arm.move_ext_axes(*positions, speed=args["speed"]))
        if cmd == "arm_home_joints":
            return {"reply": self._reply(arm.home_joints(args["joints"]))}
        if cmd == "arm_home":
            stages = arm.home_robot(include_ext_axes=args["include_ext_axes"])
        elif cmd == "arm_home_ordered":
            stages = arm.home_joints_ordered(args["joints"])
        else:
            raise ValueError(f"unsupported command {cmd}")
        if not stages:
            raise RuntimeError("homing returned no stages")
        for stage in stages:
            self._reply(stage["reply"])
        return {"stages": stages}

    def stop(self):
        with self._gate:
            self._stopping = True
            if self.arm is None or not self.arm.is_connected():
                return False
            # Bypass ManagedArm.send_json's cancelled-operation guard, but keep
            # ARRobot.send's write lock. Do not consume the worker's reply.
            self.arm.send('{"cmd":"stop"}')
            return True

    def close(self):
        with self._gate:
            for device in (self.arm, self.nano):
                if device:
                    device.disconnect()


def dispatch_arm(service, doc):
    """Return None for commands owned by the platform bridge."""
    cmd = doc.get("cmd")
    if cmd == "arm_get_status":
        return service.status()
    if cmd == "arm_get_action":
        action_id = doc.get("action_id")
        if not isinstance(action_id, str):
            return {"msg": "error", "error": "action_id must be a string"}
        return service.action(action_id)
    if cmd == "arm_stop":
        return service.stop()
    if cmd in service.COMMANDS:
        args = {k: v for k, v in doc.items() if k not in ("cmd", "request_id")}
        return service.submit(cmd, args, doc.get("request_id"))
    return None
