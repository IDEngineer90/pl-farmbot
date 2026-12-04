# ar4_moves.py
# Builds and sends AR4 "MJ" move-joint commands to the Teensy controller.
# Command layout confirmed against the official AR4.py controller (Move J
# handling, ~line 3330) and the sendRobotPos()/moveJ() reply format in
# AR4_teensy41_sketch_v6.5.ino.
#
# MJ command layout (fields must appear in this order, no separators):
#   MJ X<val>Y<val>Z<val>Rz<val>Ry<val>Rx<val>J7<val>J8<val>J9<val>
#      S<type><val>Ac<val>Dc<val>Rm<val>W<wristCon>Lm<loopMode>
# - speed type: "s" seconds, "m" mm/s, "p" percent
# - loop_mode: 6 digits (0/1), one per joint J1..J6
# (no "Rnd" field - the official controller never sends one for MJ moves)
#
# Reply layout (sendRobotPos): A..F joint angles, G..L cartesian pose,
# M speedViolation, N debug text, O flag, P/Q/R = J7/J8/J9 position.
# Field parsing below assumes N/O (freeform debug/flag text) are empty,
# which is the default (DEBUG off) - a non-empty debug string can break it.

import ar4_teensy

_REPLY_FIELDS = "ABCDEFGHIJKLMNOPQR"


def build_move_command(x, y, z, rz, ry, rx, j7=0.0, j8=0.0, j9=0.0,
                        speed_type="p", speed_val=50.0,
                        accel=10.0, decel=10.0, accel_ramp=50.0,
                        wrist_con="0", loop_mode="000000"):
    """Build an MJ (move joint) command string for the AR4 Teensy firmware."""
    if speed_type not in ("s", "m", "p"):
        raise ValueError("speed_type must be 's' (seconds), 'm' (mm/s), or 'p' (percent)")
    if len(loop_mode) != 6 or any(c not in "01" for c in loop_mode):
        raise ValueError("loop_mode must be 6 digits of 0/1, one per joint J1..J6")

    return (
        "MJ"
        f"X{x}Y{y}Z{z}Rz{rz}Ry{ry}Rx{rx}"
        f"J7{j7}J8{j8}J9{j9}"
        f"S{speed_type}{speed_val}"
        f"Ac{accel}Dc{decel}Rm{accel_ramp}"
        f"W{wrist_con}"
        f"Lm{loop_mode}"
    )


def parse_reply(line):
    """Parse a moveJ reply: position fields, or an ER/EL error."""
    if not line:
        return None
    if line.startswith("ER"):
        return {"error": "kinematic"}
    if line.startswith("EL"):
        return {"error": "axis_limit", "faults": line[2:]}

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
    return fields


def move_j(x, y, z, rz, ry, rx, timeout=10.0, **kwargs):
    """Send an MJ move command and wait for the position/error reply."""
    cmd = build_move_command(x, y, z, rz, ry, rx, **kwargs)
    ar4_teensy.send(cmd)
    return parse_reply(ar4_teensy.read_line(timeout=timeout))


# RJ (move to joint/axis target) - no X/Y/Z/Rz/Ry/Rx fields, so no inverse
# kinematics needed to move J7-J9 alone. Firmware moves the delta between
# current step count and the target's (value + axisLimNeg) * StepDeg
# (AR4_teensy41_sketch_v6.5.ino ~line 5120-5139), same sendRobotPos/ER/EL
# reply as MJ.

# This robot's homed state (see ar4_home.py SP_CMD/CE_CMD): J1-J6 angles
# at rest, J7-J9 position = 0.0, external-axis StepDeg = 400 steps / 4.0
# rotation = 100 steps per position unit for all three.
_HOME_ANGLES = (0.000, 0.000, -88.992, 0.000, 0.000, 0.000)
_EXT_STEP_DEG = 100.0

_current_angles = list(_HOME_ANGLES)
_current_ext = [0.0, 0.0, 0.0]  # J7, J8, J9 position, zero at home


def build_rj_command(angles, ext_pos, speed_type="p", speed_val=50.0,
                      accel=10.0, decel=10.0, accel_ramp=50.0,
                      wrist_con="0", loop_mode="000000"):
    """Build an RJ (move to joint/axis target) command string."""
    a, b, c, d, e, f = angles
    j7, j8, j9 = ext_pos
    return (
        "RJ"
        f"A{a}B{b}C{c}D{d}E{e}F{f}"
        f"J7{j7}J8{j8}J9{j9}"
        f"S{speed_type}{speed_val}"
        f"Ac{accel}Dc{decel}Rm{accel_ramp}"
        f"W{wrist_con}"
        f"Lm{loop_mode}"
    )


def move_ext_axis_steps(axis, steps, timeout=10.0, **kwargs):
    """Jog J7, J8, or J9 by a relative step count from its last known
    position (starts at 0.0, i.e. homed). J1-J6 are held at their last
    known angles so only the requested axis moves."""
    if axis not in (7, 8, 9):
        raise ValueError("axis must be 7, 8, or 9")
    idx = axis - 7
    _current_ext[idx] += steps / _EXT_STEP_DEG
    cmd = build_rj_command(_current_angles, _current_ext, **kwargs)
    ar4_teensy.send(cmd)
    return parse_reply(ar4_teensy.read_line(timeout=timeout))
