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

# ================= CONFIG =================
RTK_BAUD = int(os.environ.get("RTK_BAUD", "115200"))
# Auto-detected (the port streaming NMEA sentences), not a fixed
# /dev/ttyUSBx - see serial_ports.py. Set the RTK_PORT env var to pin it
# if auto-detection ever picks wrong.
RTK_PORT = serial_ports.find_gnss_port(
    baud=RTK_BAUD, exclude=[os.environ["ARDUINO_PORT"]] if os.environ.get("ARDUINO_PORT") else None
)

NTRIP_HOST = "clients.onocoy.com"
NTRIP_PORT = 2101
MOUNTPOINT = "NRBY_ADV"
# Real credentials - never hardcode these (this file is public on GitHub).
# Set NTRIP_USER/NTRIP_PASSWORD as environment variables wherever this runs.
NTRIP_USER = os.environ.get("NTRIP_USER", "")
NTRIP_PASSWORD = os.environ.get("NTRIP_PASSWORD", "")

MISSION_FILE = "mission.json"
PROGRESS_FILE = "progress.json"
LOG_FILE = "robot_log.csv"

# Heading freshness / COG fallback
HEADING_TIMEOUT_S = 2.0
MIN_COG_MOVE_M = 0.30

# ================= SERIAL =================
rtk = serial.Serial(RTK_PORT, RTK_BAUD, timeout=1)
time.sleep(2)

# ================= STATE =================
state_lock = threading.Lock()

# Position
lat = None
lon = None
last_gga_ts = 0.0

# GGA quality fields
fix_quality = 0
sats = 0
hdop = None

# Heading (from GNHPR)
current_heading = None
last_hpr_ts = 0.0
hpr_quality = None
hpr_sats = None
pitch = None
roll = None

# Course-over-ground fallback
prev_lat = None
prev_lon = None
gps_heading = None

# Mission progress
waypoint_index = 0

# ================= MISSION =================
def load_mission():
    if not os.path.exists(MISSION_FILE):
        return []
    with open(MISSION_FILE, "r") as f:
        return json.load(f)

def save_progress(idx: int):
    with open(PROGRESS_FILE, "w") as f:
        json.dump({"index": int(idx)}, f)

def load_progress():
    if not os.path.exists(PROGRESS_FILE):
        return 0
    try:
        return int(json.load(open(PROGRESS_FILE)).get("index", 0))
    except Exception:
        return 0

MISSION = load_mission()
waypoint_index = load_progress()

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

def parse_gga(sentence: str):
    """
    $GNGGA,time,lat,N,lon,E,fix,sats,hdop,alt,M,...
    talker may be GN/GP/GA/etc. We match by 'GGA' in caller.
    """
    global lat, lon, last_gga_ts, fix_quality, sats, hdop
    parts = sentence.split(",")
    if len(parts) < 10:
        return
    try:
        fq = int(parts[6]) if parts[6] else 0
        la = nmea_to_decimal(parts[2], parts[3]) if fq > 0 else None
        lo = nmea_to_decimal(parts[4], parts[5]) if fq > 0 else None
        if fq > 0 and (la is None or lo is None or not -90 <= la <= 90 or not -180 <= lo <= 180):
            return
        st = int(parts[7]) if parts[7] else 0
        hp = float(parts[8]) if parts[8] else None

        now = time.time()
        with state_lock:
            lat = la
            lon = lo
            fix_quality = fq
            sats = st
            hdop = hp
            last_gga_ts = now
    except Exception:
        pass

def parse_gnhpr(sentence: str):
    """
    UM982 attitude sentence:
      $GNHPR,utc,heading,pitch,roll,quality,sats,...*CS
    """
    global current_heading, last_hpr_ts, hpr_quality, hpr_sats, pitch, roll
    main = sentence.split("*", 1)[0]
    parts = main.split(",")
    if len(parts) < 5:
        return
    try:
        hdg = float(parts[2]) % 360 if parts[2] else None
        pit = float(parts[3]) if parts[3] else None
        rol = float(parts[4]) if parts[4] else None
        q = int(parts[5]) if len(parts) > 5 and parts[5] else None
        st = int(parts[6]) if len(parts) > 6 and parts[6] else None

        if hdg is None or not math.isfinite(hdg):
            return

        now = time.time()
        with state_lock:
            current_heading = hdg
            last_hpr_ts = now
            pitch = pit
            roll = rol
            hpr_quality = q
            hpr_sats = st
    except Exception:
        pass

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
            while b"\n" in buffer:
                line, buffer = buffer.split(b"\n", 1)
                line = line.decode(errors="ignore").strip()
                if not line.startswith("$"):
                    continue

                # Position (any talker)
                if line[3:6] == "GGA":
                    parse_gga(line)
                    continue

                # Heading/attitude (specifically GNHPR)
                if line.startswith("$GNHPR"):
                    parse_gnhpr(line)
                    continue

            if len(buffer) > 8192:
                buffer = b""

        except Exception:
            # USB disconnects otherwise spin and starve camera processing.
            time.sleep(0.25)

# Start threads automatically on import
if NTRIP_USER and NTRIP_PASSWORD:
    threading.Thread(target=ntrip_thread, daemon=True).start()
threading.Thread(target=gnss_reader, daemon=True).start()
