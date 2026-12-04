# ar4_home_789_run.py
# Standalone script: homes J9, then J7+J8 (each a separate LL call), jogs
# J7+J8 together and then J9 by a step count via RJ, then homes the 6DOF
# arm (J2 alone, then J1+J3+J4+J5+J6 together, per the J2-before-J1
# collision note in ar4_home.py). No other project files needed.
#
# Confirmed against AR4_teensy41_sketch_v6.5.ino's LL handler (~line 3742):
# J7/J8/J9 DO have real limit switches (J7calPin=36, J8calPin=37,
# J9calPin=38) and a real seek-to-limit routine, unlike what an earlier
# (incomplete) check of this firmware suggested. LL drives each requested
# axis to its limit switch fast, backs off, re-approaches slow, then moves
# to a calibrated center position - this actually moves the motors.
#
# LL command format: LL + 9 request flags (A-I, 1=home this joint/0=skip)
# + 9 calibration offsets (J-R, one per joint, degrees/units added on top
# of the found limit position). All calibration offsets are 0 across every
# LL call in this script.
#
# apply_calibration() (UP+CE+SP) runs first and does not move anything -
# it only sets the StepDeg/axisLimNeg scale and step counters every other
# command interprets values against. Skipping it was the cause of an
# earlier incident where an RJ move meant to jog J7 also drove J3 and J5:
# the firmware was running on its compiled-default scale, so the "hold
# still" angles this script sent for J1-J6 didn't match the firmware's
# real internal reference and produced a nonzero step delta. move_ext_axis_steps()
# also queries the live position (RP) before every RJ move and echoes
# every other axis straight back, as a second, independent guard against
# that happening again.
#
# Requires: pip install pyserial

import re
import time
import serial

TEENSY_PORT = "/dev/ttyACM0"
TEENSY_BAUD = 9600  # matches Serial.begin(9600) in the .ino sketch

# LL homing is split into separate calls rather than one combined
# request: J9 alone first, then J7+J8 together, then (for the 6DOF arm)
# J2 alone before the remaining five - J2 must home before J1 to avoid a
# collision (see the note in ar4_home.py's __main__). All calibration
# offsets (J-R) are 0 for this robot except J1calOff (the "J" field) =
# 12.0, matching ar4_home.py's HOME_J1_CMD.
HOME_J9_CMD = "LLA0B0C0D0E0F0G0H0I1J0K0L0M0N0O0P0Q0R0"
HOME_J7_J8_CMD = "LLA0B0C0D0E0F0G1H1I0J0K0L0M0N0O0P0Q0R0"
HOME_J2_CMD = "LLA0B1C0D0E0F0G0H0I0J0K0L0M0N0O0P0Q0R0"
HOME_REST5_CMD = "LLA1B0C1D1E1F1G0H0I0J12.0K0L0M0N0O0P0Q0R0"

# UP/CE/SP calibration, copied from ar4_home.py's confirmed-working
# UP_CMD/CE_CMD/SP_CMD (this robot's real saved Ar/ARconfig.json values,
# J7MotDir/J9MotDir flipped, J9CalDir left unflipped - see ar4_home.py's
# top-of-file comment for the full history). Required before RJ moves:
# without it the firmware runs on its COMPILED DEFAULT StepDeg/axisLimNeg
# for every joint, not this robot's real calibration, so any "current
# angle" value we send for J1-J6 is meaningless to the firmware and can
# make it compute a real, nonzero step delta for joints we never meant to
# touch. (This is exactly what moved J3/J5 the first time this script
# tried an RJ move without ever sending UP/CE/SP first.)
UP_CMD = (
    "UP"
    "A0B0C0D0E0F0"
    "G0H1I1J1K1L1M0N1O0"
    "P1Q0R1S0T0U1V0W0X0"
    "Y160Z180a125b42c52d89e180f180g95h125i180j180"
    "k88.888l111.111m111.111n99.555o43.72p44.444"
    "q5.0r5.0s5.0t5.0u2.5v5.0"
    "w0x-90y0z0!0@180"
    "#0$-90%0^-90&90*-90"
    "(169.77)0+0=222.63,0_41"
    "<0>64.2?305{0}0~0"
)
CE_CMD = "CEA500.0B4.0C400.0D500.0E4.0F400.0G800.0H4.0I400.0"
SP_CMD = "SPA0.000B0.000C-88.992D0.000E0.000F0.000G0.00H0.00I0.00"

EXT_STEP_DEG = 100.0  # J7/J8/J9: 400 steps / 4.0 rotation, from CE_CMD

# J1-J6 steps/degree, from this robot's UP_CMD calibration fields k-p.
ARM_STEP_DEG = {1: 88.888, 2: 111.111, 3: 111.111, 4: 99.555, 5: 43.72, 6: 44.444}

_REPLY_FIELDS = "ABCDEFGHIJKLMNOPQR"


def apply_calibration(teensy):
    """Send UP, then CE, then SP - matches AR4.py's real startup()
    sequence and ar4_home.py's apply_calibration(). Does not move any
    motor; only sets the scale/reference the firmware uses to interpret
    every other command."""
    teensy.write((UP_CMD + "\n").encode())
    teensy.flush()
    time.sleep(0.1)
    teensy.reset_input_buffer()
    time.sleep(0.1)
    up_reply = teensy.read(teensy.in_waiting)

    time.sleep(0.1)
    teensy.write((CE_CMD + "\n").encode())
    teensy.reset_input_buffer()
    time.sleep(0.1)
    ce_reply = teensy.read(1)

    time.sleep(0.1)
    teensy.write((SP_CMD + "\n").encode())
    teensy.reset_input_buffer()
    time.sleep(0.1)
    sp_reply = teensy.read(1)

    return up_reply, ce_reply, sp_reply


def _parse_position(line):
    """Parse a sendRobotPos reply (A-F = J1-J6 angle, P/Q/R = J7-J9
    position) - AR4_teensy41_sketch_v6.5.ino ~line 1582. Raises ValueError
    if any required field is missing or non-numeric, instead of silently
    returning a partial/nonsense reading - a plain letter-search parser
    will happily "succeed" on a corrupted line if enough of the expected
    letters happen to still be present in it."""
    fields = {}
    for i, key in enumerate(_REPLY_FIELDS):
        start = line.find(key)
        if start == -1:
            continue
        end = len(line)
        for nxt in _REPLY_FIELDS[i + 1:]:
            nxt_pos = line.find(nxt, start + 1)
            if nxt_pos != -1:
                end = min(end, nxt_pos)
        fields[key] = line[start + 1:end]

    required = "ABCDEFPQR"
    missing = [k for k in required if k not in fields]
    if missing:
        raise ValueError(f"reply missing field(s) {missing}: {line!r}")
    try:
        return {k: float(fields[k]) for k in required}
    except ValueError:
        raise ValueError(f"reply has non-numeric field(s): {line!r}") from None


def _read_position_reply(teensy, timeout, retries=5, retry_delay=0.3):
    """Read one line and parse+validate it as a sendRobotPos reply,
    retrying on garbled/corrupted reads instead of trusting the first
    line blindly. Stepper motors are a common noise source on shared
    serial/ground wiring, and a line can arrive corrupted right after a
    move - this is what produced a bogus-looking "J1/J2/J5/J6 moved"
    reply and a later KeyError on a real run, even though nothing but
    the intended axis actually moved."""
    last_error = None
    for _ in range(retries):
        teensy.timeout = timeout
        line = teensy.readline().decode(errors="ignore").strip()
        if line.startswith("ER"):
            raise RuntimeError(f"firmware reported a kinematic error: {line}")
        if line.startswith("EL"):
            raise RuntimeError(f"firmware reported an axis-limit fault: {line}")
        try:
            return _parse_position(line)
        except ValueError as exc:
            last_error = exc
            time.sleep(retry_delay)
    raise RuntimeError(f"never got a valid position reply after {retries} tries: {last_error}")


def _home(teensy, cmd, timeout=30.0):
    """Send an LL homing command and block until the position reply
    comes back."""
    teensy.reset_input_buffer()
    teensy.write((cmd + "\n").encode())
    return _read_position_reply(teensy, timeout)


def home_j9(teensy, timeout=30.0):
    """Drive J9 to its limit switch and center it."""
    return _home(teensy, HOME_J9_CMD, timeout)


def home_j7_j8(teensy, timeout=30.0):
    """Drive J7 and J8 to their limit switches and center them."""
    return _home(teensy, HOME_J7_J8_CMD, timeout)


def home_j2(teensy, timeout=30.0):
    """Drive J2 to its limit switch and center it. Must run before
    home_rest5() - J2 has to clear out before J1 can safely home
    (collision note in ar4_home.py)."""
    return _home(teensy, HOME_J2_CMD, timeout)


def home_rest5(teensy, timeout=30.0):
    """Drive J1, J3, J4, J5, and J6 to their limit switches and center
    them. Run this after home_j2()."""
    return _home(teensy, HOME_REST5_CMD, timeout)


def read_position(teensy, timeout=10.0):
    """Query the firmware's live position (RP - read only, no move) so we
    never have to guess J1-J6's current angle before an RJ move."""
    teensy.reset_input_buffer()
    teensy.write(b"RP\n")
    fields = _read_position_reply(teensy, timeout)
    angles = [fields[k] for k in "ABCDEF"]
    ext = [fields[k] for k in "PQR"]
    return angles, ext


def move_ext_axes_steps(teensy, steps_by_axis, timeout=10.0,
                         speed_type="p", speed_val=50.0,
                         accel=10.0, decel=10.0, accel_ramp=50.0,
                         wrist_con="0", loop_mode="111111"):
    """Jog any combination of J7/J8/J9 together in one RJ move (move to
    joint/axis target - AR4_teensy41_sketch_v6.5.ino ~line 5051-5139).
    steps_by_axis is e.g. {7: 150, 8: 10} - each listed axis moves by its
    given relative step count from its last known position; any axis not
    listed is held at its current reading. Queries the firmware's live
    position first and echoes every other axis straight back, so J1-J6
    (and any J7-J9 axis not listed) always compute a zero step delta no
    matter what state the firmware is actually in. Returns the validated
    post-move position (not a raw, possibly-garbled reply string).

    loop_mode defaults to all-open-loop ("111111"): checkEncoders()
    (AR4_teensy41_sketch_v6.5.ino ~line 1875-1925) runs after every RJ
    move for all nine joints regardless of which one actually moved, and
    for any joint left in closed-loop mode ("0"), it overwrites that
    joint's tracked step position with its encoder reading if the two
    disagree - which corrupted J2/J5/J6's tracked position on this robot
    even though those motors never moved (see the RJ move investigation:
    J2/J5/J6 drifted by tens of degrees after J7/J8/J9-only moves, with
    no matching physical motion). This script never commands J1-J6 to
    move via RJ, so there's nothing for closed-loop checking to protect
    here."""
    for axis in steps_by_axis:
        if axis not in (7, 8, 9):
            raise ValueError("axis must be 7, 8, or 9")
    angles, ext = read_position(teensy, timeout=timeout)
    for axis, steps in steps_by_axis.items():
        ext[axis - 7] += steps / EXT_STEP_DEG

    a, b, c, d, e, f = angles
    j7, j8, j9 = ext
    cmd = (
        "RJ"
        f"A{a}B{b}C{c}D{d}E{e}F{f}"
        f"J7{j7}J8{j8}J9{j9}"
        f"S{speed_type}{speed_val}"
        f"Ac{accel}Dc{decel}Rm{accel_ramp}"
        f"W{wrist_con}"
        f"Lm{loop_mode}"
    )
    teensy.reset_input_buffer()
    teensy.write((cmd + "\n").encode())
    return _read_position_reply(teensy, timeout)


def move_ext_axis_steps(teensy, axis, steps, **kwargs):
    """Jog a single J7/J8/J9 axis by a relative step count - see
    move_ext_axes_steps()."""
    return move_ext_axes_steps(teensy, {axis: steps}, **kwargs)


def move_ext_axis_to_steps(teensy, axis, target_steps, timeout=10.0, **kwargs):
    """Jog a single J7/J8/J9 axis to an absolute step-position target
    (not a relative delta). Reads the live position first and computes
    the relative step count needed to land on target_steps, then reuses
    move_ext_axis_steps() for the actual move."""
    _angles, ext = read_position(teensy, timeout=timeout)
    current_steps = ext[axis - 7] * EXT_STEP_DEG
    delta = round(target_steps - current_steps)
    return move_ext_axis_steps(teensy, axis, delta, timeout=timeout, **kwargs)


def move_ext_axis_to_position(teensy, axis, position, **kwargs):
    """Jog a single J7/J8/J9 axis to an absolute target position - the
    same "position" unit as RP's P/Q/R fields and move_to_pose()'s
    j7/j8/j9 params (1.0 unit = EXT_STEP_DEG raw steps). Thin wrapper
    over move_ext_axis_to_steps() (converts position to the equivalent
    raw step target) rather than duplicating its current-position-read /
    delta-compute / RJ-send logic."""
    return move_ext_axis_to_steps(teensy, axis, round(position * EXT_STEP_DEG), **kwargs)


def move_arm_axes_degrees(teensy, degrees_by_axis, timeout=10.0,
                           speed_type="p", speed_val=50.0,
                           accel=10.0, decel=10.0, accel_ramp=50.0,
                           wrist_con="0", loop_mode="111111"):
    """Jog any combination of J1-J6 together in one RJ move, by a
    relative degree delta from each axis's current reading.
    degrees_by_axis is e.g. {1: 50} - J1 moves by +50 degrees from its
    last known position. Any J1-J6 axis not listed, and J7/J8/J9, are
    echoed straight back from a fresh RP read so they compute a zero
    step delta no matter what state the firmware is in - mirrors
    move_ext_axes_steps()'s guard, just in the other direction."""
    for axis in degrees_by_axis:
        if axis not in (1, 2, 3, 4, 5, 6):
            raise ValueError("axis must be 1-6")
    angles, ext = read_position(teensy, timeout=timeout)
    for axis, degrees in degrees_by_axis.items():
        angles[axis - 1] += degrees

    a, b, c, d, e, f = angles
    j7, j8, j9 = ext
    cmd = (
        "RJ"
        f"A{a}B{b}C{c}D{d}E{e}F{f}"
        f"J7{j7}J8{j8}J9{j9}"
        f"S{speed_type}{speed_val}"
        f"Ac{accel}Dc{decel}Rm{accel_ramp}"
        f"W{wrist_con}"
        f"Lm{loop_mode}"
    )
    teensy.reset_input_buffer()
    teensy.write((cmd + "\n").encode())
    return _read_position_reply(teensy, timeout)


def move_arm_axis_degrees(teensy, axis, degrees, **kwargs):
    """Jog a single J1-J6 axis by a relative degree delta - see
    move_arm_axes_degrees()."""
    return move_arm_axes_degrees(teensy, {axis: degrees}, **kwargs)


def move_arm_axis_steps(teensy, axis, steps, **kwargs):
    """Jog a single J1-J6 axis by a relative step count, converted to
    degrees via ARM_STEP_DEG (this robot's UP_CMD calibration) - same
    step-based convention as move_ext_axis_steps() for J7/J8/J9."""
    return move_arm_axis_degrees(teensy, axis, steps / ARM_STEP_DEG[axis], **kwargs)


def move_to_pose(teensy, x, y, z, rz, ry, rx, j7=0.0, j8=0.0, j9=0.0,
                  timeout=30.0, speed_type="p", speed_val=25.0,
                  accel=15.0, decel=15.0, accel_ramp=80.0,
                  wrist_con="0", loop_mode="111111"):
    """Cartesian "Move J" - AR4_teensy41_sketch_v6.5.ino's moveJ()
    (~line 2402), reached via the "MJ" command. Unlike the RJ-based
    helpers above, this does NOT read/echo the robot's current position
    first: X/Y/Z/Rz/Ry/Rx/J7/J8/J9 are sent as absolute targets exactly
    as given, same as a recorded "Move J" program line - the firmware
    solves inverse kinematics for J1-J6 itself. Field format/order
    matches Ar/AR4.py's own program-line builder (~line 3364): no "Rnd"
    field, since that's only sent for "ML"/moveL."""
    cmd = (
        "MJ"
        f"X{x}Y{y}Z{z}"
        f"Rz{rz}Ry{ry}Rx{rx}"
        f"J7{j7}J8{j8}J9{j9}"
        f"S{speed_type}{speed_val}"
        f"Ac{accel}Dc{decel}Rm{accel_ramp}"
        f"W{wrist_con}"
        f"Lm{loop_mode}"
    )
    teensy.reset_input_buffer()
    teensy.write((cmd + "\n").encode())
    return _read_position_reply(teensy, timeout)


def move_joints_absolute(teensy, j1, j2, j3, j4, j5, j6, j7=0.0, j8=0.0, j9=0.0,
                          timeout=30.0, speed_type="p", speed_val=25.0,
                          accel=15.0, decel=15.0, accel_ramp=80.0,
                          wrist_con="0", loop_mode="111111"):
    """Absolute joint-angle move - "Move R" in this project's .ar4
    program files (Ar/Home.ar4, Ar/Rest.ar4), reached via the same "RJ"
    command move_arm_axes_degrees() uses, but sent with the literal
    absolute J1-J6 angles given directly - no current-position read/echo,
    since a recorded "Move R" line already specifies every joint's
    target."""
    cmd = (
        "RJ"
        f"A{j1}B{j2}C{j3}D{j4}E{j5}F{j6}"
        f"J7{j7}J8{j8}J9{j9}"
        f"S{speed_type}{speed_val}"
        f"Ac{accel}Dc{decel}Rm{accel_ramp}"
        f"W{wrist_con}"
        f"Lm{loop_mode}"
    )
    teensy.reset_input_buffer()
    teensy.write((cmd + "\n").encode())
    return _read_position_reply(teensy, timeout)


_AR4_FIELD_RE = re.compile(r"([A-Za-z]+)\s*(-?\d+(?:\.\d+)?)")


def load_ar4_program(path):
    """Parse a .ar4 program file (this project's Move J / Move R /
    comment / Stop Program lines - see Ar/Home.ar4, Ar/Rest.ar4 for real
    examples) into a list of (cmd_type, fields) tuples: cmd_type is
    "Move J" or "Move R", fields is a dict of that line's letter-prefixed
    values (X, Y, Z, Rz, Ry, Rx, J1-J9, Sp, Ac, Dc, Rm - whichever are
    present). "##" comment lines and "Stop Program" are skipped. This
    only parses the file - nothing is sent to the Teensy here, and
    nothing from Ar/AR4.py's GUI-coupled executeRow() is reused."""
    commands = []
    with open(path) as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith("##") or line == "Stop Program":
                continue
            cmd_type = line[:6]
            if cmd_type not in ("Move J", "Move R"):
                raise ValueError(f"unsupported .ar4 command: {line!r}")
            fields = {k: float(v) for k, v in _AR4_FIELD_RE.findall(line[len(cmd_type):])}
            commands.append((cmd_type, fields))
    return commands


def run_ar4_command(teensy, cmd_type, fields, **kwargs):
    """Send one load_ar4_program() command to the Teensy via move_to_pose()
    (Move J) or move_joints_absolute() (Move R). fields' own Sp/Ac/Dc/Rm
    values are used unless overridden in kwargs."""
    speed_kwargs = dict(
        speed_val=fields.get("Sp", 25.0),
        accel=fields.get("Ac", 15.0),
        decel=fields.get("Dc", 15.0),
        accel_ramp=fields.get("Rm", 80.0),
    )
    speed_kwargs.update(kwargs)
    if cmd_type == "Move J":
        return move_to_pose(
            teensy, fields["X"], fields["Y"], fields["Z"],
            fields["Rz"], fields["Ry"], fields["Rx"],
            j7=fields.get("J7", 0.0), j8=fields.get("J8", 0.0), j9=fields.get("J9", 0.0),
            **speed_kwargs)
    if cmd_type == "Move R":
        return move_joints_absolute(
            teensy, fields["J1"], fields["J2"], fields["J3"],
            fields["J4"], fields["J5"], fields["J6"],
            j7=fields.get("J7", 0.0), j8=fields.get("J8", 0.0), j9=fields.get("J9", 0.0),
            **speed_kwargs)
    raise ValueError(f"unsupported .ar4 command type: {cmd_type!r}")


def run_ar4_program(teensy, commands, on_j9_rising=None, on_j9_falling=None, **kwargs):
    """Run every command returned by load_ar4_program(), in order.

    Tracks each command's J9 target (0.0 when a command doesn't specify
    J7-J9) across the sequence: on_j9_rising() fires right before a
    command whose J9 crosses from <=0 to >0 (this robot's dig-down
    direction), on_j9_falling() fires right before a command whose J9
    crosses from >0 back to <=0 (retracting - back to 0/home counts as
    "off", same as truly negative, since a recorded program retracting
    J9 typically returns it to exactly 0.00 rather than a negative
    value). Lets a caller toggle an external motor (e.g. the digger, on
    the base Arduino, not the Teensy) in step with J9's actual direction
    of travel without this module knowing anything about that motor's
    own serial connection.

    Returns the last position reply."""
    pos = None
    prev_j9 = 0.0
    for cmd_type, fields in commands:
        j9 = fields.get("J9", 0.0)
        if prev_j9 <= 0 and j9 > 0 and on_j9_rising:
            on_j9_rising()
        elif prev_j9 > 0 and j9 <= 0 and on_j9_falling:
            on_j9_falling()
        pos = run_ar4_command(teensy, cmd_type, fields, **kwargs)
        prev_j9 = j9
    return pos


def _check_arm_unchanged(before, after, tol=0.5):
    """Warn loudly if J1-J6 moved more than tol degrees between two
    validated position readings - a real move, not corrupted serial data,
    would show up here."""
    for key in "ABCDEF":
        if abs(after[key] - before[key]) > tol:
            print(f"  !! WARNING: J{'ABCDEF'.index(key) + 1} moved "
                  f"{before[key]:.3f} -> {after[key]:.3f} - stop and check the arm!")


def homing(teensy):
    """Full homing sequence: calibration (no motion), then J9, J7+J8,
    J2, and finally J1+J3+J4+J5+J6 - in that order, for the collision and
    calibration-scale reasons documented above. Returns the position
    reply from the last homing call."""
    print("Applying calibration (no motion)...")
    apply_calibration(teensy)

    print("Homing J9 (motor will move)...")
    pos = home_j9(teensy)
    print("position reply:", pos)

    print("Homing J7+J8 (motors will move)...")
    pos = home_j7_j8(teensy)
    print("position reply:", pos)

    print("Homing J2 (arm - motor will move)...")
    pos = home_j2(teensy)
    print("position reply:", pos)

    print("Homing J1+J3+J4+J5+J6 (arm - motors will move)...")
    pos = home_rest5(teensy)
    print("position reply:", pos)

    return pos


def dig_position(teensy, pos):
    """Jog J7+J8 together (150 / 10 steps), then J9 (200 steps), from the
    position homing() left the robot in. Warns if J1-J6 shift during
    either move (see _check_arm_unchanged). Returns the final position."""
    before = pos
    print("Moving J7+J8 together (150 / 10 steps)...")
    pos = move_ext_axes_steps(teensy, {7: 2500, 8: 200})
    print("reply:", pos)
    _check_arm_unchanged(before, pos)

    before = pos
    print("Moving J9 (200 steps)...")
    pos = move_ext_axis_steps(teensy, 9, 500)
    print("reply:", pos)
    _check_arm_unchanged(before, pos)

    return pos


if __name__ == "__main__":
    teensy = serial.Serial(TEENSY_PORT, TEENSY_BAUD, timeout=1)
    time.sleep(2)
    # Discard anything already sitting in the receive buffer before we
    # send a single byte - a Teensy doesn't reset on USB reconnect, so a
    # reply line an earlier (e.g. crashed) run never read can otherwise
    # bleed into this run's very first read and look like a fresh fault.
    teensy.reset_input_buffer()

    pos = homing(teensy)
    pos = dig_position(teensy, pos)

    teensy.close()
