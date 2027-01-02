# gnss_rtk.py
# UM982 RTK rover helper: NTRIP->RTCM forwarding + NMEA parsing
# Designed for your AUTO code:
#   - lat, lon always updated from GGA
#   - heading from $GNHPR (dual antenna)
#   - exposes: last_gga_ts, last_hpr_ts, fix_quality, sats, hdop
#   - get_heading(lat, lon) returns heading (HPR if fresh) else course-over-ground (if moved) else None
#   - safe angle_error()

import os
import time
import math
import json
import serial
import socket
import base64
import threading
from datetime import datetime

import serial_ports
import nmea_rtk

# ================= CONFIG =================
RTK_BAUD = 115200
# Auto-detected (the port streaming NMEA sentences), not a fixed
# /dev/ttyUSBx - see serial_ports.py. Set the RTK_PORT env var to pin it
# if auto-detection ever picks wrong.
RTK_PORT = serial_ports.find_gnss_port(baud=RTK_BAUD)

NTRIP_HOST = "clients.onocoy.com"
NTRIP_PORT = 2101
MOUNTPOINT = "NRBY_ADV"
# Real credentials - never hardcode these (this file is public on GitHub).
# Set NTRIP_USER/NTRIP_PASSWORD as environment variables wherever this runs.
NTRIP_USER = os.environ.get("NTRIP_USER", "")
NTRIP_PASSWORD = os.environ.get("NTRIP_PASSWORD", "")

LOG_FILE = "robot_log.csv"

# Heading freshness / COG fallback
HEADING_TIMEOUT_S = 2.0
MIN_COG_MOVE_M = 0.30

# ================= SERIAL =================
rtk = serial.Serial(RTK_PORT, RTK_BAUD, timeout=1, exclusive=True)
time.sleep(2)

# ================= STATE =================
state_lock = threading.Lock()

# Position
lat = None
lon = None
last_gga_ts = 0.0
gga_epoch = None

# GGA quality fields
fix_quality = 0
sats = 0
hdop = None

# Heading (from GNHPR)
current_heading = None
last_hpr_ts = 0.0
hpr_epoch = None
hpr_quality = None
hpr_sats = None
pitch = None
roll = None

# Course-over-ground fallback
prev_lat = None
prev_lon = None
gps_heading = None

# Mission and waypoint state belongs exclusively to MissionTracker.

# ================= LOGGING =================
if not os.path.exists(LOG_FILE):
    with open(LOG_FILE, "w") as f:
        f.write("time,lat,lon,heading,dist_to_wp,state,center,left,right,rtk_status,waypoint_index\n")

def log_event(lat_v, lon_v, heading_v, dist_to_wp, state, center, left, right, fix_text, idx):
    with open(LOG_FILE, "a") as f:
        f.write(f"{datetime.now()},{lat_v},{lon_v},{heading_v},{dist_to_wp},{state},{center},{left},{right},{fix_text},{idx}\n")

# ================= HELPERS =================
def haversine(lat1, lon1, lat2, lon2):
    R = 6371000.0
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dp, dl = math.radians(lat2 - lat1), math.radians(lon2 - lon1)
    a = math.sin(dp / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    return 2 * R * math.atan2(math.sqrt(a), math.sqrt(1 - a))

def bearing(lat1, lon1, lat2, lon2):
    y = math.sin(math.radians(lon2 - lon1)) * math.cos(math.radians(lat2))
    x = (math.cos(math.radians(lat1)) * math.sin(math.radians(lat2)) -
         math.sin(math.radians(lat1)) * math.cos(math.radians(lat2)) *
         math.cos(math.radians(lon2 - lon1)))
    return (math.degrees(math.atan2(y, x)) + 360) % 360

def angle_error(target, current):
    """Safe: returns 0.0 if missing inputs (prevents crashes)."""
    if target is None or current is None:
        return 0.0
    e = target - current
    while e > 180:
        e -= 360
    while e < -180:
        e += 360
    return e

def _predict_heading(lat_v, lon_v):
    """Course-over-ground heading from movement; returns None until moved enough."""
    global prev_lat, prev_lon, gps_heading
    if prev_lat is None or prev_lon is None:
        prev_lat, prev_lon = lat_v, lon_v
        return gps_heading

    d = haversine(prev_lat, prev_lon, lat_v, lon_v)
    if d < MIN_COG_MOVE_M:
        return gps_heading

    raw = bearing(prev_lat, prev_lon, lat_v, lon_v)
    if gps_heading is None:
        gps_heading = raw
    else:
        gps_heading = (gps_heading + 0.3 * angle_error(raw, gps_heading)) % 360

    prev_lat, prev_lon = lat_v, lon_v
    return gps_heading

def get_heading(lat_v, lon_v):
    """
    Preferred: fresh GNHPR heading.
    Fallback: course-over-ground heading if moved enough.
    Else: None.
    """
    with state_lock:
        h = current_heading
        ts = last_hpr_ts

    if h is not None and (time.time() - ts) < HEADING_TIMEOUT_S:
        return h

    if lat_v is None or lon_v is None:
        return None

    return _predict_heading(lat_v, lon_v)

# ================= NMEA PARSING =================
def nmea_to_decimal(raw, direction):
    if not raw or not direction:
        return None
    raw = float(raw)
    deg = int(raw // 100)
    minutes = raw - deg * 100
    dec = deg + minutes / 60.0
    if direction in ("S", "W"):
        dec *= -1
    return dec

def parse_gga(sentence):
    global lat, lon, last_gga_ts, fix_quality, sats, hdop, gga_epoch
    try:
        p = nmea_rtk.parse_gga(sentence)
    except (TypeError, ValueError, OverflowError):
        return  # invalid checksum/fields never extend freshness
    with state_lock:
        # Duplicate UTC samples never extend freshness. A fix-loss report
        # still invalidates position immediately, including at the same UTC.
        if not nmea_rtk.newer_epoch(p["epoch"], gga_epoch):
            if p["quality"] != 4:
                fix_quality = p["quality"]
                if p["quality"] == 0:
                    lat = lon = None
            return
        lat, lon = p["lat"], p["lon"]
        fix_quality, sats, hdop = p["quality"], p["satellites"], p["hdop"]
        gga_epoch, last_gga_ts = p["epoch"], time.time()


def parse_gnhpr(sentence):
    global current_heading, last_hpr_ts, hpr_quality, hpr_sats, pitch, roll, hpr_epoch
    try:
        p = nmea_rtk.parse_hpr(sentence)
    except (TypeError, ValueError, OverflowError):
        return
    with state_lock:
        if not nmea_rtk.newer_epoch(p["epoch"], hpr_epoch):
            if p["quality"] != hpr_quality or p["heading"] is None:
                current_heading = None
                hpr_quality = p["quality"]
            return
        current_heading, hpr_quality, hpr_sats = p["heading"], p["quality"], p["satellites"]
        pitch, roll = p["pitch"], p["roll"]
        hpr_epoch, last_hpr_ts = p["epoch"], time.time()


# ================= GNSS THREADS =================
def _connect_ntrip():
    if not NTRIP_USER or not NTRIP_PASSWORD:
        raise RuntimeError(
            "NTRIP_USER/NTRIP_PASSWORD not set - export them as environment "
            "variables before starting (credentials are no longer hardcoded here)."
        )
    s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    s.connect((NTRIP_HOST, NTRIP_PORT))
    auth = base64.b64encode(f"{NTRIP_USER}:{NTRIP_PASSWORD}".encode()).decode()
    request = (
        f"GET /{MOUNTPOINT} HTTP/1.0\r\n"
        f"User-Agent: NTRIP PythonClient\r\n"
        f"Authorization: Basic {auth}\r\n\r\n"
    )
    s.sendall(request.encode())
    resp = s.recv(1024)
    if b"200 OK" not in resp:
        raise Exception("NTRIP failed")
    return s

def ntrip_thread():
    while True:
        try:
            s = _connect_ntrip()
            while True:
                data = s.recv(1024)
                if not data:
                    raise Exception("RTCM disconnected")
                rtk.write(data)
        except Exception as e:
            print("NTRIP error:", e)
            time.sleep(3)

def gnss_reader():
    buffer = b""
    while True:
        try:
            data = rtk.read(1024)
            if not data:
                continue

            buffer += data
            if len(buffer) > 16384 and b"\n" not in buffer:
                buffer = b""
                continue
            while b"\n" in buffer:
                line, buffer = buffer.split(b"\n", 1)
                line = line.decode(errors="ignore").strip()
                if not line.startswith("$"):
                    continue

                # Position (any talker)
                if len(line) >= 7 and line[3:6] == "GGA" and line[6] == ",":
                    parse_gga(line)
                    continue

                # Heading/attitude (specifically GNHPR)
                if line.startswith("$GNHPR"):
                    parse_gnhpr(line)
                    continue

        except Exception:
            pass

# Start threads automatically on import
threading.Thread(target=ntrip_thread, daemon=True).start()
threading.Thread(target=gnss_reader, daemon=True).start()

