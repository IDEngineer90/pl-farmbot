# platform_client.py
# JSON client for IDGPMotorAccelWithDigger_v2.ino (the base platform
# Arduino driving PL3.7.py) - mirrors the style of ARrobots.ARrobot.ARRobot
# (the AR4 arm's official client) so both robots are controlled through a
# similar object shape, but deliberately simpler: that firmware's loop()
# never blocks on an in-progress move (AccelStepper.run() is non-blocking
# and readSerialCommands() runs every iteration regardless of motor
# state), so there's no analogue of ARRobot's write_lock/command_lock
# split needed here - a plain send-then-maybe-read is enough.
#
# The firmware still understands the original single-letter protocol
# (F/B/L/R/S/U/D/X/1/2/3/I) unchanged - this client is an additive way to
# talk to it, not a required migration. PL3.7.py's own send()/stop() keep
# working exactly as they are until/unless someone chooses to switch them
# over to this class.

import json
import serial


class PlatformRobot:

    def __init__(self, port=None, baudrate=115200, timeout=1):
        self.port = port
        self.baudrate = baudrate
        self.timeout = timeout
        self.serial_connection = None

    def connect(self):
        if self.is_connected():
            return True

        if self.port in (None, "", "None"):
            raise ValueError("No serial port selected")

        self.serial_connection = serial.Serial(
            port=self.port,
            baudrate=self.baudrate,
            timeout=self.timeout
        )

        return self.is_connected()

    def is_connected(self):
        return (
            self.serial_connection is not None
            and self.serial_connection.is_open
        )

    def disconnect(self):
        if self.is_connected():
            self.serial_connection.close()

    def send_json(self, command_dict):
        if not self.is_connected():
            raise RuntimeError("Platform is not connected")

        command = json.dumps(command_dict) + "\n"
        self.serial_connection.write(command.encode())

    def read_response(self):
        if not self.is_connected():
            raise RuntimeError("Platform is not connected")

        line = self.serial_connection.readline().decode(errors="ignore").strip()
        return line or None

    def read_json(self):
        line = self.read_response()
        if not line:
            return None
        try:
            return json.loads(line)
        except json.JSONDecodeError:
            return {"msg": "raw", "data": line}

    def hello(self):
        """Firmware identify - returns {"msg":"hello","board":"PLBASE","firmware":"2.0"}."""
        self.send_json({"cmd": "hello"})
        return self.read_json()

    def drive(self, direction):
        """
        Start continuous drive in one direction. Does NOT auto-stop -
        same semantics as the old F/B/L/R single-letter commands: call
        stop()/stop_drive() to halt. Pulsing for a bounded duration is the
        caller's responsibility (see PL3.7.py's steer_cycle_cmd/
        avoid_cycle_cmd for that pattern), not this firmware's.

        Parameters:
            direction: "forward", "back", "left", or "right"
        """
        if direction not in ("forward", "back", "left", "right"):
            raise ValueError("direction must be forward/back/left/right")
        self.send_json({"cmd": "drive", "dir": direction})

    def stop(self):
        """Stop BOTH the wheels and the third motor. New in v2.0 - the old
        protocol only ever had these as two separate commands."""
        self.send_json({"cmd": "stop"})

    def stop_drive(self):
        """Stop only the wheels (old 'S')."""
        self.send_json({"cmd": "stop_drive"})

    def stop_third(self):
        """Stop only the third motor (old 'X')."""
        self.send_json({"cmd": "stop_third"})

    def third_motor(self, direction):
        """
        Start the third motor (digger auger).

        Parameters:
            direction: "up" or "down"
        """
        if direction not in ("up", "down"):
            raise ValueError("direction must be up/down")
        self.send_json({"cmd": "third_motor", "dir": direction})

    def set_third_speed(self, speed):
        """
        Parameters:
            speed: "slow", "medium", or "fast" (old '1'/'2'/'3')
        """
        if speed not in ("slow", "medium", "fast"):
            raise ValueError("speed must be slow/medium/fast")
        self.send_json({"cmd": "set_third_speed", "speed": speed})

    def set_precision(self, on):
        """
        Scale wheel max speed down while True (PRECISION_SPEED_FRACTION in
        the firmware). This is the first real implementation of the
        "Precision" button - PL3.7.py has sent the legacy 'P' command for
        this since early versions, but the firmware never had a case for
        it; that single-letter 'P' remains a no-op even in v2.0 firmware,
        only this JSON command actually does anything.
        """
        self.send_json({"cmd": "set_precision", "on": bool(on)})

    def get_status(self):
        """
        Returns a dict: {"msg":"status", "wheels_running":bool,
        "dirA":int, "dirB":int, "third_motor_running":bool,
        "third_speed":float, "precision":bool}, or None on timeout.

        New in v2.0 - the old firmware never sent any status at all.
        """
        self.send_json({"cmd": "get_status"})
        return self.read_json()
