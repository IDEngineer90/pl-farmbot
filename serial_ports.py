# serial_ports.py
# Auto-detects which USB-serial device is the Arduino and which is the GNSS/RTK
# receiver, since /dev/ttyUSBx (or COMx) numbering is not stable across replug/OS.
#
# Detection strategy:
#   - GNSS port: the one streaming NMEA sentences ($..GGA / $GNHPR) at RTK_BAUD.
#   - Arduino port: the one that replies "PLBASE" to an "I" (identify) command
#     at ARDUINO_BAUD - see the 'I' case added to handleCommand() in
#     IDGPMotorAccelWithDigger.ino. Both are now positively identified, not one
#     by elimination of the other, so this still works if a third serial device
#     shows up (extra USB-serial adapter, etc.) instead of assuming exactly two.
#
# Either device can still be pinned explicitly via environment variables
# (ARDUINO_PORT / RTK_PORT), which take priority over auto-detection.

import os
import time
import serial
import serial.tools.list_ports as list_ports


def _candidate_ports(exclude=None):
    """Only real USB-serial adapters (/dev/ttyUSB* on Linux) - comports()
    also turns up other serial devices on a Pi (e.g. the GPIO UART at
    /dev/ttyAMA0 or the /dev/serial0 alias), which aren't the Arduino or
    GNSS receiver and would just waste a probe/timeout each on those."""
    exclude = {os.path.realpath(device) for device in (exclude or []) if device}
    return [
        p.device for p in list_ports.comports()
        if os.path.realpath(p.device) not in exclude and "USB" in p.device.upper()
    ]


def find_gnss_port(baud=115200, read_seconds=2.0, exclude=None, env_var="RTK_PORT"):
    """Identify the GNSS/RTK receiver by listening for NMEA sentences."""
    override = os.environ.get(env_var)
    if override:
        if os.path.realpath(override) in {os.path.realpath(p) for p in (exclude or []) if p}:
            raise RuntimeError(f"{env_var} conflicts with an excluded serial port")
        return override

    candidates = _candidate_ports(exclude)
    for device in candidates:
        try:
            with serial.Serial(device, baud, timeout=0.5) as ser:
                deadline = time.time() + read_seconds
                buf = b""
                while time.time() < deadline:
                    buf += ser.read(256)
                    if b"$" in buf and (b"GGA" in buf or b"HPR" in buf):
                        return device
        except (OSError, serial.SerialException):
            continue

    raise RuntimeError(
        "Could not auto-detect GNSS/RTK port (no NMEA data seen on any serial port). "
        f"Candidate ports seen: {candidates or '(none)'}. "
        f"Set the {env_var} environment variable to override."
    )


def _probe_arduino(device, baud, timeout):
    """Send 'I' and check for the "PLBASE" identify reply (handleCommand()'s
    'I' case in IDGPMotorAccelWithDigger.ino). Opening the port resets the
    Arduino (DTR toggling on most boards), so this waits for it to reboot
    before sending anything - same 2s settle used everywhere else in this
    project after opening a fresh connection to it."""
    try:
        with serial.Serial(device, baud, timeout=timeout) as ser:
            time.sleep(2)
            ser.reset_input_buffer()
            ser.write(b"I\n")
            deadline = time.time() + timeout
            buf = b""
            while time.time() < deadline:
                buf += ser.read(64)
                if b"PLBASE" in buf:
                    return True
    except (OSError, serial.SerialException):
        pass
    return False


def find_arduino_port(baud=115200, timeout=2.0, exclude=None, env_var="ARDUINO_PORT"):
    """Identify the base Arduino by sending 'I' and checking for the
    "PLBASE" identify reply."""
    override = os.environ.get(env_var)
    if override:
        if os.path.realpath(override) in {os.path.realpath(p) for p in (exclude or []) if p}:
            raise RuntimeError(f"{env_var} conflicts with an excluded serial port")
        return override

    candidates = _candidate_ports(exclude)
    for device in candidates:
        if _probe_arduino(device, baud, timeout):
            return device

    raise RuntimeError(
        "Could not auto-detect Arduino port (no port replied 'PLBASE' to "
        f"the identify command). Candidate ports seen: {candidates or '(none)'}. "
        "If the Arduino is one of these, it likely still needs the updated "
        "sketch (with the 'I' -> \"PLBASE\" case) uploaded via the Arduino IDE. "
        f"Set the {env_var} environment variable to override."
    )
