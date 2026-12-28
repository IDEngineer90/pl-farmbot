# ar4_v8_client.py
# Thin subclass of the official ARrobots.ARrobot.ARRobot client, adding the
# handful of commands the AR4 v8.1 Teensy firmware supports that this
# version of the vendored client doesn't wrap yet:
#   - config_ext_axis  (teensy81.ino:5914-5951) - JSON equivalent of the old
#     "CE" command, configures J7/J8/J9 length/rotation/steps.
#   - zero_j7 / zero_j8 / zero_j9 (teensy81.ino:5955-5972) - JSON equivalent
#     of the old "Z7"/"Z8"/"Z9" commands.
#   - get_ext_axes / move_ext_axes - read/move J7/J8/J9 (e.g. a dig/slide
#     carriage), reusing the existing move_joints "j" field's 9-axis
#     layout instead of a separate command.
#   - home_robot - the safe, fixed-order homing sequence (J9, then J7+J8,
#     then J2, then J1+J3, J4+J5, J6), built on the inherited calibrate()
#     method instead of ar4_home_789_run.py's old "LL" serial commands.
#   - home_joints_ordered - "ordered homing": home an arbitrary subset of
#     joints independently, one axis per calibrate() call, always in a
#     fixed safe relative order (J2 before J1).
#   - home_joints - home a single joint or any number together in ONE
#     combined calibrate() call, exactly as given, with NO ordering/
#     splitting guard - for use only when the robot isn't configured as
#     a digger (see its own docstring for why that matters).
#
# Also OVERRIDES move_joint_angles(): upstream always hardcodes j7/j8/j9
# to 0 in every move_joints call, which is harmless only as long as
# nothing ever moves the external axes off zero. Once move_ext_axes()
# exists, that hardcoding would silently undo it on the next plain
# 6-DOF move - see that method's own docstring below.
#
# Kept as a subclass rather than editing ARrobot.py directly, so that file
# stays a clean, diffable copy of upstream - see its own header comment.

import json
import logging
import math
import os
import time

_LOG = logging.getLogger(__name__)

from ARrobots.ARrobot import ARRobot


def _stop_flag_reason(reply):
    """
    A robot_pos reply's "flag" field can carry a stop condition even
    though "msg" is still plain "robot_pos" (no "error") - confirmed
    against the real v8.1 firmware source (Annin-Robotics/ar4-hmi, tag
    v8.1):
      - "EB": physical E-stop button pressed (teensy81.ino:5390-5394,
        EstopProg/sendRobotPosRaw).
      - "EC" + one digit per J1-J6 (e.g. "EC100000"): an encoder
        discrepancy/collision flag per joint (teensy81.ino:2356 etc,
        checkEncoders()) - sent whenever at least one of those six
        digits is "1".
    A caller iterating multiple calibrate()/move stages must check this
    after EVERY stage, not just rely on msg=="error"/None - neither EB
    nor EC changes "msg", so a loop that only breaks on those two would
    keep sending further stages after a real stop condition already
    fired. Returns a human-readable reason string, or None if the reply
    is clean.
    """
    if not isinstance(reply, dict):
        return None
    flag = reply.get("flag")
    if not flag:
        return None
    if flag == "EB":
        return "physical E-stop button pressed (flag=EB)"
    if flag.startswith("EC") and "1" in flag[2:]:
        joints = [str(i + 1) for i, bit in enumerate(flag[2:8]) if bit == "1"]
        return f"encoder discrepancy/collision on J{','.join(joints)} (flag={flag})"
    return None


def _finite_values(values, count):
    return (isinstance(values, (list, tuple)) and len(values) == count
            and all(type(v) in (int, float) and math.isfinite(v) for v in values))


def _full_position(reply):
    return _finite_values(reply.get("j"), 6) and _finite_values(reply.get("pose"), 9)


def external_move_timeout(speed):
    """Conservative full-travel reply budget, not a motion duration or
    safety authorization. 25% is the existing normal default. An operator
    may set ARM_EXT_MOVE_TIMEOUT_AT_25_S from supervised measurements.
    Slow moves scale the budget, with a hard 600-second ceiling.
    """
    if type(speed) not in (int, float) or not math.isfinite(speed) or not 1 <= speed <= 100:
        raise ValueError("external-axis speed must be 1-100 percent")
    base = float(os.environ.get("ARM_EXT_MOVE_TIMEOUT_AT_25_S", "120"))
    if not math.isfinite(base) or not 120 <= base <= 600:
        raise ValueError("ARM_EXT_MOVE_TIMEOUT_AT_25_S must be 120-600 seconds")
    return min(600.0, base * max(1.0, 25.0 / speed))


class AR4RobotV8(ARRobot):
    # AR4 v8.1's checkEncoders() checks a joint only when its LoopMode
    # is 0; 1 means open-loop step counting for that joint. The firmware
    # reads these six digits on EACH motion command, not in update_params.
    # Default to encoder monitoring until a trusted hardware config is
    # loaded successfully. Never infer mode from an alarm or an AI request.
    _ENCODER_MOTION_COMMANDS = frozenset({
        "move_joints", "move_j", "move_l", "move_a", "move_c", "move_vis",
        "live_joint_jog", "live_cart_jog", "live_tool_jog", "jog_t",
        "write_gcode_move", "write_gcode_move_precalc",
    })

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self._encoder_loop_mode = "000000"
        self._serial_sync_required = False
        self._serial_prepare_required = False

    @property
    def encoder_loop_mode(self):
        """Host-configured J1-J6 motion mode (not a firmware readback)."""
        return self._encoder_loop_mode

    @property
    def serial_sync_required(self):
        """An ambiguous serial exchange is not proof of calibration."""
        return self._serial_sync_required

    @property
    def serial_prepare_required(self):
        """Latched until the controller completes a non-motion preparation."""
        return self._serial_prepare_required

    def mark_serial_prepared(self):
        if self.serial_sync_required:
            raise RuntimeError("serial synchronization still unresolved")
        self._serial_prepare_required = False

    def _mark_serial_uncertain(self):
        self._serial_sync_required = True
        self._serial_prepare_required = True

    def _read_typed_reply(self, timeout, classify):
        """One bounded read loop; never resend the request. Stop commands
        can still write on the vendor's separate write lock. The plugin
        serial transaction lock excludes concurrent ordinary readers.
        """
        port = self.serial_connection
        if port is None or not self.is_connected():
            raise RuntimeError("Robot is not connected")
        original = port.timeout
        deadline = time.monotonic() + timeout
        try:
            while True:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    return None
                read_timeout = min(0.25, remaining)
                if port.timeout != read_timeout:
                    port.timeout = read_timeout
                reply = self.read_json()
                if reply is None:
                    continue
                if not isinstance(reply, dict):
                    raise RuntimeError("invalid AR4 serial reply")
                if reply.get("msg") == "tele" and not reply.get("flag"):
                    if self.telemetry_callback is not None:
                        try:
                            self.telemetry_callback([float(v) for v in reply.get("j", [])[:6]])
                        except Exception:
                            pass
                    continue
                if classify(reply):
                    return reply
        finally:
            port.timeout = original

    def hello(self):
        """Issue exactly one non-motion identity request. v8.1 has no
        request ID. An outstanding clean robot_pos may arrive before the
        identity; do not mistake it for a firmware version response.
        Never discard an alarm, error or malformed response. A valid
        identity only resynchronizes this exchange, not calibration.
        """
        # A failed handshake must require non-motion preparation later.
        prior_prepare = self._serial_prepare_required
        self._mark_serial_uncertain()
        self.send_json({"cmd": "hello"})
        discarded_position = False

        def classify(reply):
            nonlocal discarded_position
            if reply.get("flag") or reply.get("msg") == "error":
                raise RuntimeError("AR4 handshake encountered flagged/error reply: " + repr(reply))
            if (isinstance(reply.get("FirmwareVersion"), str)
                    and "RobotModel" in reply and "Configured" in reply):
                return True
            if reply.get("msg") == "robot_pos" and _full_position(reply):
                discarded_position = True
                _LOG.warning("Ignored delayed robot_pos during AR4 identity handshake")
                return False
            raise RuntimeError("unexpected AR4 identity reply: " + repr(reply))

        reply = self._read_typed_reply(5.0, classify)
        if reply is None:
            raise TimeoutError("AR4 identity response timed out; inspect serial communication")
        self._serial_sync_required = False
        self._serial_prepare_required = prior_prepare or discarded_position
        return reply

    def get_position(self):
        if self.serial_sync_required:
            raise RuntimeError("AR4 serial exchange unresolved; inspect robot and run non-motion initialization first")
        return super().get_position()

    def update_params(self, config_file="defaults.json"):
        # Keep the upstream update_params wire format, including its encoder
        # scaling values; zeroing CPR or drive microsteps is not a way to
        # disable encoder checks. Only the host uses encoder_loop_mode.
        config_path = self._find_config_file(config_file)
        with open(config_path, encoding="utf-8") as f:
            config = json.load(f)
        mode = config.get("encoder_loop_mode", "000000")
        if not isinstance(mode, str) or len(mode) != 6 or any(c not in "01" for c in mode):
            raise ValueError("encoder_loop_mode must be a six-character string of 0/1 (J1-J6)")

        payload = self._build_update_params_payload(config)
        self.send_json({"cmd": "update_params", "params": payload})
        response = self.read_response()
        if response == "PARAMETERS_UPDATED":
            self._encoder_loop_mode = mode
            return response
        return f"UPDATE FAILED: {response}"

    def send_json(self, command_dict):
        cmd = command_dict.get("cmd")
        if self.serial_sync_required and cmd not in ("hello", "stop"):
            raise RuntimeError("AR4 serial exchange unresolved; inspect and perform non-motion initialization")
        if cmd in self._ENCODER_MOTION_COMMANDS:
            # Centralize this for inherited Cartesian/linear/spline moves,
            # joint moves and external-axis moves. A caller cannot silently
            # override the hardware configuration.
            if "loop_mode" in command_dict and command_dict["loop_mode"] != self.encoder_loop_mode:
                raise ValueError("motion loop_mode conflicts with configured encoder_loop_mode")
            command_dict = dict(command_dict, loop_mode=self.encoder_loop_mode)
        elif "1" in self.encoder_loop_mode and cmd in {
            "correct_position", "home_position", "play_gcode_file",
            "play_gcode_file_steps",
        }:
            # These paths can read absent encoders or execute motion without
            # accepting our per-motion loop mode (SD playback uses stored
            # settings). Do not use them for an encoder-free configuration.
            raise ValueError(f"{cmd} is not supported with open-loop joints")
        return super().send_json(command_dict)

    def config_ext_axis(self, j7, j8, j9):
        """
        Configure the external axes (J7/J8/J9): length (mm), rotation
        (motor revolutions for that length), and steps (motor steps per
        that same rotation) - same three numbers the old "CE" command took
        per axis. Firmware computes StepDeg = steps/rot and axisLimPos =
        length from these (teensy81.ino:5919-5947).

        Parameters:
            j7, j8, j9: each [length_mm, rotations, steps]

        Returns:
            dict: {"ok": bool, "raw": <raw reply line>}

        NOTE: the firmware's success reply is the literal string
        "Ext_Axes_Calebrated" - that misspelling is in the firmware itself
        (teensy81.ino:5950), not a typo here. Matched verbatim below.
        """
        self.send_json({
            "cmd": "config_ext_axis",
            "j7": list(j7),
            "j8": list(j8),
            "j9": list(j9)
        })

        raw = self.read_response()
        return {"ok": raw == "Ext_Axes_Calebrated", "raw": raw}

    def _zero_axis(self, cmd):
        self.send_json({"cmd": cmd})
        return self._wait_for_message(["robot_pos", "error"], timeout=10)

    def zero_j7(self):
        """Zero J7's step counter at its current physical position."""
        return self._zero_axis("zero_j7")

    def zero_j8(self):
        """Zero J8's step counter at its current physical position."""
        return self._zero_axis("zero_j8")

    def zero_j9(self):
        """Zero J9's step counter at its current physical position."""
        return self._zero_axis("zero_j9")

    def get_pose(self):
        """
        Override upstream ARRobot.get_pose(): the real v8.1 firmware's
        robot_pos reply carries a 9-value "pose" field -
        [x,y,z,rx,ry,rz,J7_pos,J8_pos,J9_pos] (teensy81.ino:1904-1913,
        sendRobotPosSpline/sendRobotPos), not just the 6-value Cartesian
        pose this method's name/callers (arm_get_pose's schema promises
        exactly 6 values) expect. Slice to the first 6 here; J7/J8/J9
        are get_ext_axes()'s job below, off the same field.
        """
        position = self.get_position()
        if position is None:
            return None
        pose = position.get("pose")
        if pose is None:
            return None
        return list(pose[:6])

    def get_ext_axes(self):
        """
        Read J7/J8/J9's current position - same "position" units as
        move_ext_axes()/config_ext_axis's axisLimPos below, NOT raw motor
        steps or mm.

        Reads indices 6-8 of the robot_pos reply's "pose" field
        (teensy81.ino:1904-1913: pose = [x,y,z,rx,ry,rz,J7_pos,J8_pos,
        J9_pos]) - confirmed directly against the real v8.1 firmware
        source (Annin-Robotics/ar4-hmi, tag v8.1), not inferred.

        An earlier version of this method read joints[6:9] off
        get_joints() (the "j" field) instead - "j" is ONLY J1-J6 in this
        firmware (teensy81.ino:1985-1992, also confirmed against source),
        always exactly 6 elements, so `len(joints) < 9` was always true
        and this ALWAYS returned None. That silently made every caller's
        `get_ext_axes() or [0, 0, 0]` fallback fire on every single call -
        see move_joint_angles() below, where that fallback used to reset
        J7/J8/J9 to 0 on every plain 6-DOF move.
        """
        position = self.get_position()
        if position is None:
            return None
        pose = position.get("pose")
        if pose is None or len(pose) < 9:
            return None
        return list(pose[6:9])

    def test_limit_switches(self):
        """
        J1-J6 limit-switch state only - the real firmware
        (teensy81.ino:5595-5624) reports only these six; there is no
        equivalent command for J7/J8/J9's limit switches. Those can only
        be verified by actually running calibration/zeroing on them (see
        home_robot()/zero_j7/j8/j9 below) - do not assume a pre-check for
        them exists.

        Returns the raw reply line (NOT JSON - a plain string like
        " J1 = 0   J2 = 1   J3 = 0   J4 = 0   J5 = 0   J6 = 0"), or None
        if nothing came back.
        """
        self.send_json({"cmd": "test_limit_switches"})
        return self.read_response()

    def move_ext_axes(self, j7, j8, j9, speed=25, acc=10, dec=10):
        """
        Move external axes J7/J8/J9 to absolute positions, holding the
        current J1-J6 pose unchanged.

        The firmware's move_joints "j" field takes all 9 axes together
        as absolute targets - upstream move_joint_angles() always sends
        zeros for j7/j8/j9, which is why it's overridden below. Reads
        the live J1-J6 pose first and echoes it straight back, so this
        call only moves J7/J8/J9 - mirrors ar4_home_789_run.py's
        move_ext_axes_steps() echo-back guard (there against RJ's
        closed-loop encoder drift; here just so a J7-J9-only move
        doesn't also re-target J1-J6).
        """
        timeout = external_move_timeout(speed)
        current = self.get_joints()
        if not _finite_values(current, 6):
            raise RuntimeError("could not read current joint position")
        target = [j7, j8, j9]
        if not _finite_values(target, 3):
            raise ValueError("external-axis targets must be finite numbers")

        def classify(reply):
            if reply.get("msg") in ("error", "robot_pos"):
                return True
            raise RuntimeError("unexpected external-axis motion reply: " + repr(reply))

        try:
            self.send_joint_targets(current, target, speed, acc, dec)
            reply = self._read_typed_reply(timeout, classify)
            if reply is None:
                self._mark_serial_uncertain()
                return None
            if reply.get("msg") == "error" or reply.get("flag"):
                # Preserve the actual firmware reply for the state machine.
                self._mark_serial_uncertain()
                return reply
            # Firmware step-count agreement, not an independent physical
            # position measurement. Reject a mismatched or incomplete reply.
            if (not _full_position(reply)
                    or any(abs(a - b) > 0.1 for a, b in zip(reply["j"], current))
                    or any(abs(a - b) > 0.1 for a, b in zip(reply["pose"][6:9], target))):
                raise RuntimeError("external-axis completion position differs from target; inspect without retry")
            return reply
        except Exception:
            self._mark_serial_uncertain()
            raise

    def home_robot(self, include_ext_axes=True):
        """
        Full homing sequence, via the vendored calibrate() wrapper around
        the v8.1 JSON "calibrate"/"calibrate_stage2" commands (teensy81.ino's
        calibrateLimits()) - the JSON-protocol equivalent of the old "LL"
        command ar4_home_789_run.py's homing() used.

        Runs each axis GROUP in its own separate calibrate() call, in the
        six-stage order used by the Pi. The historical calibration note in
        ar4_v8_defaults.json records the J2-before-J1 prerequisite.
        The runtime sequence is: J9 alone, then J7+J8 together,
        then J2 ALONE (must run before J1 - homing J1 and J2 together risks
        a physical collision on this robot, per that file's notes and
        ar4_home_789_run.py's own J2-before-J1 comment), then J1+J3
        together with this robot's real J1calOff=12.0 offset, then J4+J5
        together, then finally J6 alone. The original firmware-confirmed
        grouping was J1+J3+J4+J5+J6 all in one calibrate() call; splitting
        that into these three smaller groups preserves the documented order.
        This does not prove physical clearance; independently verify the
        full staged swept paths on the configured hardware before motion.

        Deliberately NOT exposed as a raw calibrate(stage1=..., offsets=...)
        passthrough - that would let a caller request an unsafe axis
        grouping/order by mistake, which is exactly the collision risk this
        method exists to avoid. If a different axis grouping is ever
        genuinely needed, call self.calibrate() directly instead of adding
        parameters here that could recreate that risk.

        Parameters:
            include_ext_axes: if False, skips the J9 and J7+J8 stages -
                homes only the 6-DOF arm, leaving the dig/slide carriage
                wherever it currently is.

        Returns:
            list of {"stage": <name>, "reply": <calibrate() result or None
            on timeout>}, in the order actually run. Stops after the first
            stage that times out (reply is None) or returns an "error"
            message - homing should not continue past a faulted stage.
        """
        stages = []
        if include_ext_axes:
            stages.append(("home_j9", [0, 0, 0, 0, 0, 0, 0, 0, 1], [0] * 9))
            stages.append(("home_j7_j8", [0, 0, 0, 0, 0, 0, 1, 1, 0], [0] * 9))
        stages.append(("home_j2", [0, 1, 0, 0, 0, 0, 0, 0, 0], [0] * 9))
        stages.append(("home_j1_j3", [1, 0, 1, 0, 0, 0, 0, 0, 0], [12.0, 0, 0, 0, 0, 0, 0, 0, 0]))
        stages.append(("home_j4_j5", [0, 0, 0, 1, 1, 0, 0, 0, 0], [0] * 9))
        stages.append(("home_j6", [0, 0, 0, 0, 0, 1, 0, 0, 0], [0] * 9))

        results = []
        for name, stage1, offsets in stages:
            reply = self.calibrate(stage1=stage1, offsets=offsets)
            results.append({"stage": name, "reply": reply})
            if reply is None or reply.get("msg") == "error" or _stop_flag_reason(reply):
                break
        return results

    # Flattened, individual-axis version of home_robot()'s 6 documented
    # groups, used by home_joints_ordered() below. Only the RELATIVE order
    # here is load-bearing for safety (J2 before J1) - home_joints_ordered()
    # homes one axis per calibrate() call rather than the six groups in home_robot().
    # Independently review swept paths for the selected configuration.
    _HOME_ORDER = (9, 7, 8, 2, 1, 3, 4, 5, 6)
    _HOME_OFFSETS = {1: 12.0}  # ar4_home_789_run.py's HOME_REST5_CMD "J" field

    @staticmethod
    def _validate_joint_set(joints):
        requested = {int(j) for j in joints}
        if not requested:
            raise ValueError("joints must not be empty")
        if any(j < 1 or j > 9 for j in requested):
            raise ValueError("joints must each be 1-9")
        return requested

    def home_joints_ordered(self, joints):
        """
        Home an arbitrary subset of joints (1-9) INDEPENDENTLY, one axis
        at a time - each its own separate calibrate() call, never
        combined with another axis in the same call. Use home_robot()
        instead for a full homing pass (faster - batches axes already
        confirmed safe together); use this to rehome a single joint, or
        an arbitrary combination, without touching the rest, while still
        guaranteeing the one documented safety requirement below.

        Always runs in _HOME_ORDER's relative order regardless of the
        order `joints` is given in, so J2 is always homed before J1 if
        both are requested - homing them simultaneously risks a physical
        collision on THIS robot's current configuration (dig/slide
        carriage attached - see home_robot()'s docstring). Homing them
        one at a time here, rather than together, removes that risk
        entirely rather than just reordering around it. See the plain
        home_joints() below for a version that skips this guard
        entirely, for use when that collision geometry doesn't apply.

        Parameters:
            joints: iterable of ints, each 1-9 (duplicates ignored).

        Returns:
            list of {"stage": "home_j<N>", "reply": ...}, in the order
            actually run. Stops after the first stage that times out
            (reply is None) or returns an "error" message.
        """
        requested = self._validate_joint_set(joints)

        results = []
        for axis in self._HOME_ORDER:
            if axis not in requested:
                continue
            stage1 = [1 if a == axis else 0 for a in range(1, 10)]
            offsets = [self._HOME_OFFSETS.get(axis, 0.0) if a == axis else 0.0 for a in range(1, 10)]
            reply = self.calibrate(stage1=stage1, offsets=offsets)
            results.append({"stage": f"home_j{axis}", "reply": reply})
            if reply is None or reply.get("msg") == "error" or _stop_flag_reason(reply):
                break
        return results

    def home_joints(self, joints):
        """
        Home a single joint, or any number of joints together, in ONE
        calibrate() call, exactly as given - no forced order, no
        splitting into separate calls.

        Unlike home_joints_ordered() above, this does NOT guard against
        homing J1 and J2 together, which risks a physical collision on
        this robot's current configuration WITH the dig/slide carriage
        attached (see home_robot()'s docstring). Use this only when the
        robot is set up for something other than digging, where that
        specific collision geometry doesn't apply - otherwise use
        home_joints_ordered() or home_robot() instead.

        Parameters:
            joints: iterable of ints, each 1-9 (duplicates ignored).

        Returns:
            the single calibrate() reply dict, or None on timeout.
        """
        requested = sorted(self._validate_joint_set(joints))

        stage1 = [1 if a in requested else 0 for a in range(1, 10)]
        offsets = [self._HOME_OFFSETS.get(a, 0.0) if a in requested else 0.0 for a in range(1, 10)]
        return self.calibrate(stage1=stage1, offsets=offsets)

    def move_joint_angles(self, j1, j2, j3, j4, j5, j6, speed=25, acc=10, dec=10):
        """
        Override upstream ARRobot.move_joint_angles(): that version
        always sends j7/j8/j9 as 0, which would silently drive the
        external axes back to 0 on every plain 6-DOF move, undoing
        whatever move_ext_axes() above last set them to. Echo the live
        ext-axis reading back instead, so a J1-J6-only move leaves
        J7/J8/J9 wherever they actually are.

        Raises if the current ext-axis position can't be read, rather
        than falling back to [0, 0, 0] - that fallback used to be the
        ALWAYS-taken path (see get_ext_axes()'s docstring) and would
        silently drive a loaded dig/slide carriage back to its limit
        switch on every ordinary arm move. Reject the move instead.
        """
        ext = self.get_ext_axes()
        if ext is None:
            raise RuntimeError(
                "could not read current external-axis (J7/J8/J9) position - "
                "refusing to move J1-J6, since this would otherwise silently "
                "reset J7/J8/J9 to 0"
            )

        self.send_joint_targets([j1, j2, j3, j4, j5, j6], ext, speed, acc, dec)
        return self.wait_joint_targets()

    def send_joint_targets(self, joints, ext_axes, speed=25, acc=10, dec=10):
        """Send a nine-axis target from one validated position snapshot.

        Splitting send/wait lets the controller arbitrate a stop against
        dispatch without preventing a stop during the reply wait.
        The caller owns the position/limit/readiness validation.
        """
        if len(joints) != 6 or len(ext_axes) != 3:
            raise ValueError("expected six joint angles and three external-axis positions")
        self.send_json({
            "cmd": "move_joints",
            "j": list(joints) + list(ext_axes),
            "spd_type": "percent",
            "spd": speed,
            "acc": acc,
            "dec": dec
        })

    def wait_joint_targets(self):
        try:
            reply = self._wait_for_message(["robot_pos", "error"], timeout=120)
            if reply is None or reply.get("msg") == "error" or reply.get("flag"):
                self._mark_serial_uncertain()
            return reply
        except Exception:
            self._mark_serial_uncertain()
            raise

    def send_cartesian_targets(self, pose, ext_axes, speed=5, acc=10, dec=10):
        """v8.1 move_j accepts J7-J9 explicitly in pose[6:9].
        Host must approve the joint-interpolated path before dispatch.
        """
        if len(pose) != 6 or len(ext_axes) != 3:
            raise ValueError("expected six pose values and three external-axis positions")
        self.send_json({"cmd": "move_j", "pose": list(pose) + list(ext_axes),
                        "spd_type": "percent", "spd": speed,
                        "acc": acc, "dec": dec, "w": "A"})

    def read_line(self):
        """
        Override upstream ARRobot.read_line(): that version does a
        strict decode("utf-8"), which raises UnicodeDecodeError if the
        firmware's reply contains invalid bytes. That happens in
        practice on a freshly-flashed Teensy whose EEPROM identity
        block (DriverModel/SerialNumber/AssetTag/RobotModel/
        RobotVersion) has never been written by the vendor's
        set_robot_id step - unwritten flash reads back as raw 0xFF,
        which the firmware stuffs into hello()'s JSON string fields
        as-is. That crashed hello() (and therefore arm_initialize)
        with a raw UnicodeDecodeError instead of surfacing the
        Configured=false / empty-RobotModel checks tools.py's
        arm_initialize already has for exactly this situation (see its
        "set_robot_id first" error).

        ARRobot's other read paths (_drain_pending/queue_move/command)
        already decode with errors="replace" for the same reason;
        only read_line() (used by hello()/get_position(), so also
        get_joints()/get_pose()) didn't. Matching that existing
        tolerant pattern here, rather than editing the vendored
        ARrobot.py directly - see this file's own header comment for
        why upstream stays untouched.
        """
        if not self.is_connected():
            raise RuntimeError("Robot is not connected")

        return self.serial_connection.readline().decode(errors="replace").strip()
