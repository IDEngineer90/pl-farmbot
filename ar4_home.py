# ar4_home.py
# Homing commands for all 9 joints via the Teensy controller.
#
# J1-J6 each home individually via single-axis LL calls (exact shape from
# AR4.py's calRobotJ1..calRobotJ6, ~line 8337-8528), using this robot's
# saved MotDir/CalDir/limits/DH params from Ar/ARconfig.json unchanged -
# no flips needed for these six, unlike J7/J9. J2 MUST home before J1 -
# see the collision note in __main__.
#
# Sequence now matches how AR4.py itself actually does it:
#   1. Once, right after connecting: send UP, then CE, then SP - same as
#      AR4.py's real startup() (~line 2048-2058: updateParams -> calExtAxis
#      -> sendPos -> requestPos). Values below are hardcoded from this
#      robot's real saved calibration (Ar/ARconfig.json), EXCEPT:
#        - J7MotDir flipped "1"->"0" (confirmed working)
#        - J9CalDir flipped "0"->"1", with J9MotDir left at its default "1"
#      CONFIRMED WORKING on hardware: J7 (MotDir=0/CalDir=0, a "match"
#      state) and J9 (MotDir=1/CalDir=1, also a "match" state) both home
#      opposite to J8 (MotDir=1/CalDir=0, "mismatch", untouched), and all
#      three stop right at their switch. Earlier attempts at a J9CalDir
#      flip looked like they caused a runaway, and a J9MotDir flip alone
#      looked like it caused a wrong/halfway stop - both turned out to be
#      caused by the combined multi-axis LL call and/or the missing CE/SP
#      calibration steps, not by CalDir=1 itself. Once single-axis LL
#      calls and full UP+CE+SP were in place, this combination works.
#   2. Then home J7, J8, J9 with THREE SEPARATE single-axis LL calls, one
#      at a time - not one combined call. This matches AR4.py's real
#      per-joint calibrate buttons (calRobotJ7/J8/J9, AR4.py ~line
#      8530-8613) byte-for-byte, including the "J0.0K0.0...R0.0" calOff
#      tail (all zero in this robot's saved calibration).

import time

import ar4_teensy

UP_CMD = (
    "UP"
    "A0B0C0D0E0F0"                              # TFx,TFy,TFz,TFrz,TFry,TFrx
    "G0H1I1J1K1L1M0N1O0"                        # J1-J9 MotDir (M=J7MotDir=0, flipped; N=J8MotDir=1, unchanged; O=J9MotDir=0, flipped)
    "P1Q0R1S0T0U1V0W0X0"                        # J1-J9 CalDir (V=J7CalDir=0, unchanged; W=J8CalDir=0, unchanged; X=J9CalDir=0, unchanged)
    "Y160Z160a90b42c52d89e180f180g105h105i180j180"  # J1-J6 PosLim/NegLim
    "k88.888l111.111m111.111n99.555o43.72p44.444"    # J1-J6 StepDeg
    "q5.0r5.0s5.0t5.0u2.5v5.0"                  # J1-J6 EncMult
    "w0x-90y0z0!0@180"                          # J1-J6 Theta DH
    "#0$-90%0^-90&90*-90"                       # J1-J6 Alpha DH
    "(169.77)0+0=222.63,0_41"                   # J1-J6 d DH
    "<0>64.2?305{0}0~0"                         # J1-J6 a DH
)

# CE: sets J7/J8/J9 axis length/rotation/steps -> J*axisLimPos and J*StepDeg.
# Without this, the Teensy uses its compiled defaults (axisLimPos=3450,
# StepDeg=14.2857) instead of this robot's real calibration (length=500.0,
# rotation=4.0, steps=400.0 -> StepDeg=100.0, from Ar/ARconfig.json) - a
# ~7x mismatch between what the firmware computes internally and what our
# Python-side jog/position code assumes. AR4.py always sends this right
# after UP (SaveAndApplyCalibration, AR4.py ~line 9521) - we never did
# until now. Confirmed against the CE handler, AR4_teensy41_sketch_v6.5.ino
# ~line 3507.
CE_CMD = "CEA500.0B4.0C400.0D500.0E4.0F400.0G500.0H4.0I400.0"

# SP: tells the Teensy what step position it's currently AT (J1StepM etc.),
# computed using J*StepDeg - so this must be sent AFTER CE, not before, or
# it'll compute against the wrong (compiled-default) StepDeg. Part of the
# same real startup() sequence as UP/CE (AR4.py ~line 2048-2058:
# updateParams -> calExtAxis -> sendPos -> requestPos, sleep(.1) between
# each) - we'd never sent this either. Values are this robot's real saved
# current position (Ar/ARconfig.json: J1-J6 AngCur, J7-J9 PosCur, all
# J7/J8/J9 = 0.00). Confirmed against sendPos(), AR4.py ~line 8829, and
# the SP handler, AR4_teensy41_sketch_v6.5.ino ~line 3689.
SP_CMD = "SPA0.000B0.000C-88.992D0.000E0.000F0.000G0.00H0.00I0.00"

# Single-axis LL calls for J1-J6 - exact shape confirmed from AR4.py's
# calRobotJ1..calRobotJ6 (~line 8337-8528). J2 MUST be homed before J1 -
# homing J1 first would swing it into J2 before J2 has moved clear.
HOME_J1_CMD = "LLA1B0C0D0E0F0G0H0I0J12.0K0.0L0.0M0.0N0.0O0.0P0.0Q0.0R0.0"
HOME_J2_CMD = "LLA0B1C0D0E0F0G0H0I0J0.0K0.0L0.0M0.0N0.0O0.0P0.0Q0.0R0.0"
HOME_J3_CMD = "LLA0B0C1D0E0F0G0H0I0J0.0K0.0L0.0M0.0N0.0O0.0P0.0Q0.0R0.0"
HOME_J4_CMD = "LLA0B0C0D1E0F0G0H0I0J0.0K0.0L0.0M0.0N0.0O0.0P0.0Q0.0R0.0"
HOME_J5_CMD = "LLA0B0C0D0E1F0G0H0I0J0.0K0.0L0.0M0.0N0.0O0.0P0.0Q0.0R0.0"
HOME_J6_CMD = "LLA0B0C0D0E0F1G0H0I0J0.0K0.0L0.0M0.0N0.0O0.0P0.0Q0.0R0.0"

# Single-axis LL calls - exact shape confirmed from AR4.py's calRobotJ7/J8/J9
HOME_J7_CMD = "LLA0B0C0D0E0F0G1H0I0J0.0K0.0L0.0M0.0N0.0O0.0P0.0Q0.0R0.0"
HOME_J8_CMD = "LLA0B0C0D0E0F0G0H1I0J0.0K0.0L0.0M0.0N0.0O0.0P0.0Q0.0R0.0"
# J9calOff (R field): with J9CalDir=1, stepCen = (axisLimPos + calBaseOff
# + calOff) * StepDeg = (500 + 0 + calOff) * 100.
HOME_J9_CMD = "LLA0B0C0D0E0F0G0H0I1J0.0K0.0L0.0M0.0N0.0O0.0P0.0Q0.0R0.0"


def _send_up(cmd):
    """Write cmd, flush, discard whatever comes back - matches AR4.py's
    updateParams() exactly (~line 8740): write, output-flush, sleep,
    discard input buffer, sleep, read whatever's left (read_all())."""
    ar4_teensy.teensy.write((cmd + "\n").encode())
    ar4_teensy.teensy.flush()
    time.sleep(0.1)
    ar4_teensy.teensy.reset_input_buffer()
    time.sleep(0.1)
    return ar4_teensy.teensy.read(ar4_teensy.teensy.in_waiting)


def _send_ce(cmd):
    """Write cmd, discard whatever comes back - matches AR4.py's
    calExtAxis() exactly (~line 8774): write (NO output-flush call),
    discard input buffer, sleep once, then read() - which in pyserial
    defaults to size=1, i.e. it only reads a single leftover byte, not
    the whole buffer. Kept exact on purpose to match the real behavior."""
    ar4_teensy.teensy.write((cmd + "\n").encode())
    ar4_teensy.teensy.reset_input_buffer()
    time.sleep(0.1)
    return ar4_teensy.teensy.read(1)
 

def apply_calibration():
    """Send this robot's calibration to the Teensy: UP, then CE, then SP,
    each separated by a short settle - matches AR4.py's real startup()
    sequence (~line 2048-2058). Do this once, right after connecting,
    before homing anything."""
    up_reply = _send_up(UP_CMD)
    time.sleep(0.1)
    ce_reply = _send_ce(CE_CMD)
    time.sleep(0.1)
    sp_reply = _send_ce(SP_CMD)  # same fire-and-discard shape as sendPos()
    return up_reply, ce_reply, sp_reply


def home_j1(timeout=30.0):
    """Home J1 alone via its limit switch (LL, single-axis)."""
    ar4_teensy.teensy.reset_input_buffer()
    ar4_teensy.send(HOME_J1_CMD)
    return ar4_teensy.read_line(timeout=timeout)


def home_j2(timeout=30.0):
    """Home J2 alone via its limit switch (LL, single-axis)."""
    ar4_teensy.teensy.reset_input_buffer()
    ar4_teensy.send(HOME_J2_CMD)
    return ar4_teensy.read_line(timeout=timeout)


def home_j3(timeout=30.0):
    """Home J3 alone via its limit switch (LL, single-axis)."""
    ar4_teensy.teensy.reset_input_buffer()
    ar4_teensy.send(HOME_J3_CMD)
    return ar4_teensy.read_line(timeout=timeout)


def home_j4(timeout=30.0):
    """Home J4 alone via its limit switch (LL, single-axis)."""
    ar4_teensy.teensy.reset_input_buffer()
    ar4_teensy.send(HOME_J4_CMD)
    return ar4_teensy.read_line(timeout=timeout)


def home_j5(timeout=30.0):
    """Home J5 alone via its limit switch (LL, single-axis)."""
    ar4_teensy.teensy.reset_input_buffer()
    ar4_teensy.send(HOME_J5_CMD)
    return ar4_teensy.read_line(timeout=timeout)


def home_j6(timeout=30.0):
    """Home J6 alone via its limit switch (LL, single-axis)."""
    ar4_teensy.teensy.reset_input_buffer()
    ar4_teensy.send(HOME_J6_CMD)
    return ar4_teensy.read_line(timeout=timeout)


def home_j7(timeout=30.0):
    """Home J7 alone via its limit switch (LL, single-axis)."""
    ar4_teensy.teensy.reset_input_buffer()
    ar4_teensy.send(HOME_J7_CMD)
    return ar4_teensy.read_line(timeout=timeout)


def home_j8(timeout=30.0):
    """Home J8 alone via its limit switch (LL, single-axis)."""
    ar4_teensy.teensy.reset_input_buffer()
    ar4_teensy.send(HOME_J8_CMD)
    return ar4_teensy.read_line(timeout=timeout)


def home_j9(timeout=30.0):
    """Home J9 alone via its limit switch (LL, single-axis)."""
    ar4_teensy.teensy.reset_input_buffer()
    ar4_teensy.send(HOME_J9_CMD)
    return ar4_teensy.read_line(timeout=timeout)


if __name__ == "__main__":
    # Settle delays between steps - sending these back-to-back with no
    # pause (unlike clicking each GUI button by hand, which naturally
    # takes a few seconds) was unreliable even though each command works
    # fine on its own.
    print("Connected. Sending calibration (UP)...")
    print("reply:", apply_calibration())
    time.sleep(1.0)

    # J2 MUST go first - homing J1 before J2 would swing J1 into J2 before
    # J2 has moved clear of it.
    print("Homing J2...")
    print("reply:", home_j2())
    time.sleep(1.0)

    print("Homing J1...")
    print("reply:", home_j1())
    time.sleep(1.0)

    print("Homing J3...")
    print("reply:", home_j3())
    time.sleep(1.0)

    print("Homing J4...")
    print("reply:", home_j4())
    time.sleep(1.0)

    print("Homing J5...")
    print("reply:", home_j5())
    time.sleep(1.0)

    print("Homing J6...")
    print("reply:", home_j6())
    time.sleep(1.0)

    print("Homing J7...")
    print("reply:", home_j7())
    time.sleep(1.0)

    print("Homing J8...")
    print("reply:", home_j8())
    time.sleep(1.0)

    print("Homing J9...")
    print("reply:", home_j9())