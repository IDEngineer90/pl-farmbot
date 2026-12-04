# ar4_home_run.py
# Standalone AR4 homing script - no other project files needed, just pyserial.
#
# HM drives every joint (J1-J6) to its negative axis limit - there is no
# separate X/Y/Z or per-joint homing, it's all-or-nothing.
# Confirmed against AR4_teensy41_sketch_v6.5.ino's HM handler (~line 3239):
# it ignores any input data, then replies with a position line
# (sendRobotPos - same A..R fields as moveJ) followed by "Done".
#
# Requires: pip install pyserial

import time
import serial

TEENSY_PORT = "/dev/ttyACM0"
TEENSY_BAUD = 9600  # matches Serial.begin(9600) in the .ino sketch


def home(teensy, timeout=30.0):
    """Send the HM homing command and wait for the position + Done reply."""
    teensy.write(b"HM\n")

    teensy.timeout = timeout
    pos_line = teensy.readline().decode(errors="ignore").strip()
    done_line = teensy.readline().decode(errors="ignore").strip()
    return pos_line, done_line


if __name__ == "__main__":
    teensy = serial.Serial(TEENSY_PORT, TEENSY_BAUD, timeout=1)
    time.sleep(2)

    print("Homing AR4 arm...")
    pos, done = home(teensy)
    print("position reply:", pos)
    print("status:", done)

    teensy.close()
