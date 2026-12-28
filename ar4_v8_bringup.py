# ar4_v8_bringup.py
# One-time bench-test sequence for bringing a freshly-flashed AR4 v8.1
# Teensy firmware up on THIS robot's real calibration (ar4_v8_defaults.json)
# and confirming it homes correctly before anything in planting_sequence.py
# or ar4_home_789_run.py is pointed at this new firmware/protocol.
#
# Sequence: connect -> update_params (DH/limits/motor+cal dirs/step-deg) ->
# calibrate() in 6 SEPARATE stages (J9 / J7+J8 / J2 / J1+J3 / J4+J5 / J6 -
# see ar4_v8_defaults.json's "_calibration_call_order_DO_NOT_COMBINE": J2
# must home before J1 on this arm or they collide - the new firmware still
# homes every axis flagged in one calibrate() call SIMULTANEOUSLY, same as
# the old "LL" command, so this ordering is not optional) -> config_ext_axis
# -> zero_j7/j8/j9 -> print final position for a manual sanity check.
#
# Deliberately requires typing "yes" before any motor moves - this is the
# first run against reflashed firmware, not a routine homing call. Nothing
# here is wired into PL3.7.py/planting_sequence.py yet; run this standalone,
# on the bench, with the arm clear to move through its full range.
#
# Requires: pip install pyserial

import json
import sys
import time

import serial

from ar4_v8_client import AR4RobotV8

TEENSY_PORT = "/dev/ttyACM0"  # override: set AR4_V8_PORT env var
TEENSY_BAUD = 115200          # ARrobot.py's default. NOTE: teensy81.ino:5404 still calls
                              # Serial.begin(9600) - likely harmless since Teensy 4.1's
                              # Serial is native-USB-CDC (baud arg conventionally ignored,
                              # link runs at full USB speed either way), but not verified
                              # on hardware here. If connect()/hello() hangs, try 9600.
DEFAULTS_FILE = "ar4_v8_defaults.json"

# (stage1 flags, offsets, label) - J1-J9 order, 1 = home this axis this call.
# J9/J7+J8/J2 stages match ar4_home_789_run.py's HOME_J9_CMD / HOME_J7_J8_CMD /
# HOME_J2_CMD. The last three stages split ar4_home_789_run.py's single
# HOME_REST5_CMD (J1+J3+J4+J5+J6 together) into smaller simultaneous groups -
# a pure reduction of that already firmware-confirmed combination, so no new
# bench confirmation is needed for the split itself. J1calOff=12.0 stays on
# the J1+J3 stage, matching HOME_REST5_CMD's "J" field in that same file.
CALIBRATION_STAGES = [
    ([0, 0, 0, 0, 0, 0, 0, 0, 1], [0, 0, 0, 0, 0, 0, 0, 0, 0], "J9 alone"),
    ([0, 0, 0, 0, 0, 0, 1, 1, 0], [0, 0, 0, 0, 0, 0, 0, 0, 0], "J7+J8 together"),
    ([0, 1, 0, 0, 0, 0, 0, 0, 0], [0, 0, 0, 0, 0, 0, 0, 0, 0], "J2 alone (must precede J1)"),
    ([1, 0, 1, 0, 0, 0, 0, 0, 0], [12.0, 0, 0, 0, 0, 0, 0, 0, 0], "J1+J3 together"),
    ([0, 0, 0, 1, 1, 0, 0, 0, 0], [0, 0, 0, 0, 0, 0, 0, 0, 0], "J4+J5 together"),
    ([0, 0, 0, 0, 0, 1, 0, 0, 0], [0, 0, 0, 0, 0, 0, 0, 0, 0], "J6 alone"),
]


def _is_error(response):
    return response is None or (isinstance(response, dict) and response.get("msg") == "error")


def _confirm(prompt):
    return input(prompt).strip().lower() == "yes"


def main():
    import os
    port = os.environ.get("AR4_V8_PORT", TEENSY_PORT)

    print(f"Connecting to AR4 v8.1 Teensy on {port} @ {TEENSY_BAUD}...")
    robot = AR4RobotV8(port=port, baudrate=TEENSY_BAUD, timeout=None)
    if not robot.connect():
        print("Failed to connect - check port/firmware.")
        sys.exit(1)

    try:
        hello = robot.hello()
        print("hello():", hello)

        print(f"\nLoading parameters from {DEFAULTS_FILE}...")
        result = robot.update_params(config_file=DEFAULTS_FILE)
        print("update_params():", result)
        if result != "PARAMETERS_UPDATED":
            print("Parameter load failed - stopping before any motion.")
            sys.exit(1)

        print(
            "\n!!! About to drive EVERY joint to its limit switches, in 4 stages. !!!\n"
            "Confirm the arm is clear to move through its FULL range before continuing.\n"
            "This is the first run against the reflashed firmware - go slow, watch it."
        )
        if not _confirm("Type 'yes' to begin homing: "):
            print("Aborted - nothing moved.")
            sys.exit(0)

        for stage1, offsets, label in CALIBRATION_STAGES:
            print(f"\nCalibrating: {label} (stage1={stage1}, offsets={offsets})...")
            response = robot.calibrate(stage1=stage1, offsets=offsets)
            print("  response:", response)
            if _is_error(response):
                print(f"  !! Calibration stage '{label}' failed or timed out - stopping here.")
                print("  !! Do not continue to the next stage with the arm in an unknown state.")
                sys.exit(1)
            time.sleep(0.5)

        print("\nConfiguring external axes (J7/J8/J9 length/rot/steps)...")
        with open(DEFAULTS_FILE) as f:
            ext_payload = json.load(f)["_ext_axis_config_ext_axis_command"]["payload"]
        ext_result = robot.config_ext_axis(ext_payload["j7"], ext_payload["j8"], ext_payload["j9"])
        print("  config_ext_axis():", ext_result)
        if not ext_result["ok"]:
            print("  !! config_ext_axis did not confirm - check J7/J8/J9 before trusting their position.")

        print("\nZeroing J7/J8/J9 step counters...")
        for label, zero_fn in (("J7", robot.zero_j7), ("J8", robot.zero_j8), ("J9", robot.zero_j9)):
            response = zero_fn()
            print(f"  zero_{label.lower()}():", response)

        print("\nFinal position - sanity-check this against where the arm physically sits:")
        print("  joints:", robot.get_joints())
        print("  pose:  ", robot.get_pose())

    finally:
        robot.disconnect()


if __name__ == "__main__":
    main()
