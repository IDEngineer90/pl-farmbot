# ar4_teensy.py
# Serial connection to the Teensy 4.1 board running AR4_teensy41_sketch_v6.5.ino,
# which controls the AR4 6DOF arm.

import time
import serial

# ================= CONFIG =================
TEENSY_PORT = "/dev/ttyACM0"
TEENSY_BAUD = 9600            # matches Serial.begin(9600) in the .ino sketch

# ================= SERIAL =================
teensy = serial.Serial(TEENSY_PORT, TEENSY_BAUD, timeout=1)
time.sleep(2)


def send(cmd: str):
    """Send a raw command string to the Teensy (newline-terminated)."""
    teensy.write((cmd + "\n").encode())


def read_line(timeout=None):
    """Read one line of response from the Teensy, or None if nothing arrived."""
    if timeout is not None:
        teensy.timeout = timeout
    line = teensy.readline()
    if not line:
        return None
    return line.decode(errors="ignore").strip()
