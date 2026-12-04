#!/usr/bin/env python3
# PL3 v5 - Single-file:
# Tkinter UI + RealSense depth (1 or 2 cameras) + RTK navigation + avoid/rejoin
#
# FIXES / UPDATES:
# ? OpenCV window pops immediately: visualization runs via Tk root.after() (main thread), NOT a daemon thread
# ? Two cameras: the one whose serial ends with "3601" is treated as the RIGHT camera
# ? Smarter weighted steering on fused model (GPS goal + vision free-space bias)
# ? Speed-aware ROI (dynamic band height + obstacle threshold) applied to BOTH cameras
# ? Command de-bounce to Arduino (no resending same cmd)
# ? Precision button sends 'P' (Arduino must implement toggle)

import threading
import numpy as np
import pyrealsense2 as rs
import cv2
import tkinter as tk
import time
import serial
import gnss_rtk

# ================= CONFIG =================
ARDUINO_PORT = "/dev/ttyUSB0"
ARDUINO_BAUD = 9600

BASE_SAFE_DISTANCE = 0.60
STOP_DISTANCE = 0.25
WAYPOINT_RADIUS = 0.20

MODE = "MANUAL"
RUNNING = True

TURN_SIGN = 1  # set -1 if GPS turn direction is reversed

# Avoid motion pattern
AVOID_TURN_SEC = 0.6
AVOID_FWD_SEC  = 1.2
CLEAR_FRAMES_REQUIRED = 4

# Steering motion pattern (prevents endless spin)
STEER_TURN_SEC = 0.30
STEER_FWD_SEC  = 0.70
STEER_DEADBAND_DEG = 12.0
REJOIN_ALIGN_DEG = 12.0

# Speed-aware ROI
BAND_MIN = 40
BAND_MAX = 120
BAND_BASE = 60
BAND_GAIN_PER_MPS = 35

THRESH_BASE = BASE_SAFE_DISTANCE
THRESH_GAIN_PER_MPS = 0.35
THRESH_MAX = 1.40

# Weighted steering (vision bias)
VISION_BIAS_GAIN_DEG = 18.0   # tune 10..30
VISION_WEIGHT_CLEAR = 0.12    # always-on small bias even when clear

# Edge detection (debug + closest ROI)
MIN_SEG_WIDTH_PX = 8

# Debug
DEBUG_AUTO = True
DEBUG_EVERY_N = 1

# OpenCV window settings (helps it appear immediately)
WIN_NAME = "Depth Wide (Left|Right)"
cv2.namedWindow(WIN_NAME, cv2.WINDOW_NORMAL)

# ================= SERIAL =================
arduino = serial.Serial(ARDUINO_PORT, ARDUINO_BAUD, timeout=1)
time.sleep(2)

last_cmd = None
last_heartbeat = 0.0

def send(cmd: str):
    """Send ONLY if changed (prevents Arduino accel reset)."""
    global last_cmd
    if cmd != last_cmd:
        arduino.write((cmd + "\n").encode())
        last_cmd = cmd
        print(">>", cmd)

def stop():
    """Stop only once."""
    global last_cmd
    if last_cmd != "S":
        arduino.write(b"S\n")
        last_cmd = "S"
        print(">> S")

def send_heartbeat():
    """Heartbeat without breaking command de-bounce."""
    global last_heartbeat
    if time.time() - last_heartbeat > 0.2:
        arduino.write(b"H\n")
        last_heartbeat = time.time()

# ================= REALSENSE (1 or 2 cameras) =================
ctx = rs.context()
devs = ctx.query_devices()
serials_all = [d.get_info(rs.camera_info.serial_number) for d in devs]

if len(serials_all) < 1:
    raise RuntimeError("No RealSense cameras detected")

# Use up to 2 cameras
serials = serials_all[:2]
print("Detected RealSense serials:", serials)

# IMPORTANT: serial ending with 3601 is RIGHT camera
RIGHT_SUFFIX = "3601"

def order_serials_left_right(serial_list):
    if len(serial_list) < 2:
        return serial_list[0], None
    s0, s1 = serial_list[0], serial_list[1]
    if s0.endswith(RIGHT_SUFFIX) and not s1.endswith(RIGHT_SUFFIX):
        left, right = s1, s0
    elif s1.endswith(RIGHT_SUFFIX) and not s0.endswith(RIGHT_SUFFIX):
        left, right = s0, s1
    else:
        # If ambiguous (both/none match), keep original order as (left,right)
        left, right = s0, s1
    return left, right

left_serial, right_serial = order_serials_left_right(serials)
print("Camera assignment:", "LEFT =", left_serial, "| RIGHT =", right_serial)

pipelines = {}     # serial -> pipeline
depth_scales = {}  # serial -> scale

def start_camera(serial_num):
    pipe = rs.pipeline()
    cfg = rs.config()
    cfg.enable_device(serial_num)
    cfg.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
    profile = pipe.start(cfg)
    scale = profile.get_device().first_depth_sensor().get_depth_scale()
    return pipe, scale

# Start LEFT
pL, scL = start_camera(left_serial)
pipelines[left_serial] = pL
depth_scales[left_serial] = scL

# Start RIGHT if exists
if right_serial is not None:
    pR, scR = start_camera(right_serial)
    pipelines[right_serial] = pR
    depth_scales[right_serial] = scR

latest_left = None
latest_right = None
frame_lock = threading.Lock()

def realsense_thread():
    global latest_left, latest_right, RUNNING
    while RUNNING:
        try:
            fL = pipelines[left_serial].wait_for_frames()
            dL = fL.get_depth_frame()
            arrL = np.asanyarray(dL.get_data()) if dL else None

            arrR = None
            if right_serial is not None:
                fR = pipelines[right_serial].wait_for_frames()
                dR = fR.get_depth_frame()
                arrR = np.asanyarray(dR.get_data()) if dR else None

            with frame_lock:
                latest_left = arrL
                latest_right = arrR

        except Exception:
            time.sleep(0.01)

threading.Thread(target=realsense_thread, daemon=True).start()

# ================= Vision helpers =================
def clamp(x, lo, hi):
    return lo if x < lo else hi if x > hi else x

def camera_sections_4(depth_u16, depth_scale, band_half_height):
    """
    4 vertical sections in a middle band.
    Returns: dists[4], top, bottom, w, h
    """
    h, w = depth_u16.shape
    top = max(0, h//2 - band_half_height)
    bot = min(h, h//2 + band_half_height)
    band = depth_u16[top:bot, :]

    xs = [0, w//4, w//2, (3*w)//4, w]
    dists = []
    for i in range(4):
        zone = band[:, xs[i]:xs[i+1]]
        valid = zone[zone > 0]
        d = (np.min(valid) * depth_scale) if valid.size else 999.0
        dists.append(float(d))
    return dists, top, bot, w, h

def find_segments_1d(mask: np.ndarray, min_width_px: int = 6):
    segs = []
    in_seg = False
    start = 0
    for x, v in enumerate(mask):
        if v and not in_seg:
            in_seg = True
            start = x
        elif (not v) and in_seg:
            end = x - 1
            if (end - start + 1) >= min_width_px:
                segs.append((start, end))
            in_seg = False
    if in_seg:
        end = len(mask) - 1
        if (end - start + 1) >= min_width_px:
            segs.append((start, end))
    return segs

def middle_roi_edges(depth_u16, depth_scale, obs_threshold_m, min_seg_width_px=6):
    """
    Middle horizontal line, middle third ROI, find obstacle edges.
    Returns: has_obs, left_edge_x, right_edge_x, closest_m, xL, xR
    """
    h, w = depth_u16.shape
    line_m = depth_u16[h // 2, :].astype(np.float32) * depth_scale

    xL = w // 3
    xR = 2 * w // 3
    roi = line_m[xL:xR]

    valid = (roi > 0.05) & (roi < 6.0)
    obs_mask = valid & (roi < obs_threshold_m)

    if not np.any(obs_mask):
        return False, None, None, 999.0, xL, xR

    segs = find_segments_1d(obs_mask, min_width_px=min_seg_width_px)
    closest = float(np.min(roi[obs_mask]))

    if not segs:
        return False, None, None, closest, xL, xR

    le = xL + segs[0][0]
    re = xL + segs[-1][1]
    return True, le, re, closest, xL, xR

def fused_left_center_right(depthL, scaleL, band_half_height, depthR=None, scaleR=None):
    """
    LEFT camera has 4 sections cL[0..3]
    RIGHT camera has 4 sections cR[0..3]

    One camera:
      LEFT = cL[0]
      CENTER = min(cL[1], cL[2])
      RIGHT = cL[3]

    Two cameras (8-wide = L[0..3] + R[0..3]):
      LEFT   = min(L[1], L[2])
      CENTER = min(L[2], L[3], R[0], R[1])
      RIGHT  = min(R[2], R[3])
    """
    cL, topL, botL, wL, hL = camera_sections_4(depthL, scaleL, band_half_height)
    meta = {"h": hL, "w": wL, "top": topL, "bottom": botL, "two_cam": False}

    if depthR is None or scaleR is None:
        left_dist = cL[0]
        center_dist = min(cL[1], cL[2])
        right_dist = cL[3]
        return left_dist, center_dist, right_dist, cL[:], meta

    cR, topR, botR, wR, hR = camera_sections_4(depthR, scaleR, band_half_height)
    wide = cL + cR
    meta["two_cam"] = True

    left_dist = min(cL[1], cL[2])
    center_dist = min(cL[2], cL[3], cR[0], cR[1])
    right_dist = min(cR[2], cR[3])
    return left_dist, center_dist, right_dist, wide, meta

def fused_edges(depthL, scaleL, obs_threshold_m, depthR=None, scaleR=None):
    """
    Use middle-line edges from each camera; decision uses:
      has_obs = L or R
      closest_roi = min(closest_L, closest_R)
    """
    hasL, leL, reL, cL, xLL, xRL = middle_roi_edges(depthL, scaleL, obs_threshold_m, MIN_SEG_WIDTH_PX)
    edgesL = (leL, reL, xLL, xRL)

    has_obs = hasL
    closest = cL
    edgesR = None

    if depthR is not None and scaleR is not None:
        hasR, leR, reR, cR, xLR, xRR = middle_roi_edges(depthR, scaleR, obs_threshold_m, MIN_SEG_WIDTH_PX)
        edgesR = (leR, reR, xLR, xRR)
        has_obs = hasL or hasR
        closest = min(cL, cR)

    return has_obs, edgesL, edgesR, closest

# ================= Weighted steering =================
def vision_bias_deg(left_dist, right_dist):
    """
    + => steer RIGHT, - => steer LEFT
    """
    denom = (left_dist + right_dist)
    if denom <= 1e-6:
        return 0.0
    ratio = (right_dist - left_dist) / denom  # [-1..1]
    ratio = float(clamp(ratio, -1.0, 1.0))
    return VISION_BIAS_GAIN_DEG * ratio

def vision_weight(center_dist, obs_threshold_m):
    """
    Weight ramps up as center gets close to threshold/stop.
    """
    if center_dist >= obs_threshold_m:
        return VISION_WEIGHT_CLEAR
    span = max(0.01, obs_threshold_m - STOP_DISTANCE)
    t = (obs_threshold_m - center_dist) / span  # 0 at threshold, 1 near stop
    t = float(clamp(t, 0.0, 1.0))
    return float(clamp(VISION_WEIGHT_CLEAR + 0.95 * t, 0.0, 1.0))

def blended_error_deg(last_gps_err, left_dist, center_dist, right_dist, obs_threshold_m):
    vb = vision_bias_deg(left_dist, right_dist)
    wv = vision_weight(center_dist, obs_threshold_m)
    return float(last_gps_err + wv * vb)

def steer_cycle_cmd(err_deg, phase, phase_ts, now):
    """
    Pulse-turn then pulse-forward to avoid endless spin.
    """
    if abs(err_deg) <= STEER_DEADBAND_DEG:
        return "F", "FWD", now

    if phase == "TURN":
        cmd = "R" if err_deg > 0 else "L"
        if now - phase_ts >= STEER_TURN_SEC:
            return cmd, "FWD", now
        return cmd, "TURN", phase_ts
    else:
        cmd = "F"
        if now - phase_ts >= STEER_FWD_SEC:
            return cmd, "TURN", now
        return cmd, "FWD", phase_ts

def choose_avoid_dir(left_dist, right_dist, prev=None):
    margin = 0.05
    if left_dist > right_dist + margin:
        return "LEFT"
    if right_dist > left_dist + margin:
        return "RIGHT"
    return prev if prev in ("LEFT", "RIGHT") else ("RIGHT" if right_dist >= left_dist else "LEFT")

def avoid_cycle_cmd(avoid_dir, phase, phase_ts, now):
    if phase == "TURN":
        cmd = "L" if avoid_dir == "LEFT" else "R"
        if now - phase_ts >= AVOID_TURN_SEC:
            return cmd, "FWD", now
        return cmd, "TURN", phase_ts
    else:
        cmd = "F"
        if now - phase_ts >= AVOID_FWD_SEC:
            return cmd, "TURN", now
        return cmd, "FWD", phase_ts

def quality_pacing(fix_quality: int):
    """
    Slower command changes with worse GNSS quality.
    """
    if fix_quality == 4:   # RTK Fixed
        return 0.25, 0.20
    if fix_quality == 5:   # RTK Float
        return 0.45, 0.35
    if fix_quality == 2:   # DGPS
        return 0.70, 0.55
    if fix_quality == 1:   # GPS
        return 1.00, 0.80
    return 1.00, 0.80

# ================= TK UI =================
root = tk.Tk()
root.title("Robot Control")

mode_label = tk.Label(root, text=f"Mode: {MODE}", font=("Arial", 12))
mode_label.pack(pady=5)

def toggle_mode():
    global MODE
    MODE = "AUTO" if MODE == "MANUAL" else "MANUAL"
    mode_label.config(text=f"Mode: {MODE}")
    stop()

tk.Button(root, text="Toggle AUTO / MANUAL", width=25, command=toggle_mode).pack(pady=5)

# Precision toggle
precision_state = {"on": False}
def toggle_precision():
    precision_state["on"] = not precision_state["on"]
    send("P")  # Arduino toggles internally
    prec_btn.config(text=f"Precision: {'ON' if precision_state['on'] else 'OFF'}")

prec_btn = tk.Button(root, text="Precision: OFF", width=25, command=toggle_precision)
prec_btn.pack(pady=5)

frame = tk.Frame(root)
frame.pack(pady=10)

tk.Button(frame, text="Forward", width=10, command=lambda: send("F")).grid(row=0, column=1)
tk.Button(frame, text="Left",    width=10, command=lambda: send("L")).grid(row=1, column=0)
tk.Button(frame, text="Stop",    width=10, command=stop).grid(row=1, column=1)
tk.Button(frame, text="Right",   width=10, command=lambda: send("R")).grid(row=1, column=2)
tk.Button(frame, text="Back",    width=10, command=lambda: send("B")).grid(row=2, column=1)

tk.Button(frame, text="Up",   width=10, command=lambda: send("U")).grid(row=3, column=0)
tk.Button(frame, text="Down",    width=10, command=lambda: send("D")).grid(row=3, column=1)
tk.Button(frame, text="Stop",    width=10, command=lambda: send("X")).grid(row=3, column=2)
tk.Button(frame, text="1",   width=10, command=lambda: send("1")).grid(row=4, column=0)
tk.Button(frame, text="2",    width=10, command=lambda: send("2")).grid(row=4, column=1)
tk.Button(frame, text="3",   width=10, command=lambda: send("3")).grid(row=4, column=2)

def key(event):
    if event.char == 'p':
        toggle_precision()
        return
    if MODE != "MANUAL":
        return
    if event.char == 'w': send("F")
    if event.char == 's': send("B")
    if event.char == 'a': send("L")
    if event.char == 'd': send("R")
    if event.char == 'x': stop()

root.bind("<Key>", key)

# ================= Shared "dynamic" params for visualization =================
_dyn_band_half = BAND_BASE
_dyn_obs_thresh = THRESH_BASE

# ================= Visualization (MAIN THREAD via root.after) =================
def visualization_tick():
    global RUNNING
    if not RUNNING:
        return

    with frame_lock:
        dL = None if latest_left is None else latest_left.copy()
        dR = None if latest_right is None else latest_right.copy()

    if dL is not None:
        band_half = int(globals().get("_dyn_band_half", BAND_BASE))
        obs_thr = float(globals().get("_dyn_obs_thresh", THRESH_BASE))

        if dR is None:
            Ld, Cd, Rd, wide, meta = fused_left_center_right(dL, depth_scales[left_serial], band_half)
            has_obs, eL, eR, closest_roi = fused_edges(dL, depth_scales[left_serial], obs_thr)
        else:
            Ld, Cd, Rd, wide, meta = fused_left_center_right(dL, depth_scales[left_serial], band_half, dR, depth_scales[right_serial])
            has_obs, eL, eR, closest_roi = fused_edges(dL, depth_scales[left_serial], obs_thr, dR, depth_scales[right_serial])

        # Build left vis
        visL = cv2.applyColorMap(cv2.convertScaleAbs(dL, alpha=0.03), cv2.COLORMAP_JET)
        hL, wL = visL.shape[:2]
        top = meta["top"]; bottom = meta["bottom"]
        cv2.rectangle(visL, (0, top), (wL, bottom), (0, 255, 0), 2)
        for x in (wL//4, wL//2, (3*wL)//4):
            cv2.line(visL, (x, 0), (x, hL), (255, 255, 255), 1)

        le, re, xLr, xRr = eL
        cv2.line(visL, (xLr, 0), (xLr, hL), (255, 255, 255), 1)
        cv2.line(visL, (xRr, 0), (xRr, hL), (255, 255, 255), 1)
        if le is not None and re is not None:
            cv2.line(visL, (le, 0), (le, hL), (0, 0, 255), 2)
            cv2.line(visL, (re, 0), (re, hL), (0, 0, 255), 2)

        # Build right vis if exists
        if dR is not None:
            visR = cv2.applyColorMap(cv2.convertScaleAbs(dR, alpha=0.03), cv2.COLORMAP_JET)
            hR, wR = visR.shape[:2]

            # band on right
            topR = max(0, hR//2 - band_half)
            botR = min(hR, hR//2 + band_half)
            cv2.rectangle(visR, (0, topR), (wR, botR), (0, 255, 0), 2)
            for x in (wR//4, wR//2, (3*wR)//4):
                cv2.line(visR, (x, 0), (x, hR), (255, 255, 255), 1)

            if eR is not None:
                le2, re2, xL2, xR2 = eR
                cv2.line(visR, (xL2, 0), (xL2, hR), (255, 255, 255), 1)
                cv2.line(visR, (xR2, 0), (xR2, hR), (255, 255, 255), 1)
                if le2 is not None and re2 is not None:
                    cv2.line(visR, (le2, 0), (le2, hR), (0, 0, 255), 2)
                    cv2.line(visR, (re2, 0), (re2, hR), (0, 0, 255), 2)

            vis = np.hstack([visL, visR])
        else:
            vis = visL

        gps_pos_ok = (gnss_rtk.lat is not None and gnss_rtk.lon is not None)
        heading_ready = (getattr(gnss_rtk, "last_hpr_ts", 0.0) > 0.0)
        fq = getattr(gnss_rtk, "fix_quality", 0)

        txt = f"L:{Ld:.2f} C:{Cd:.2f} R:{Rd:.2f} ROI:{closest_roi:.2f} TH:{obs_thr:.2f} BAND:{band_half} GPS:{gps_pos_ok} HPR:{heading_ready} FQ:{fq} Prec:{precision_state['on']}"
        cv2.putText(vis, txt, (20, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0,255,255), 2)

        cv2.imshow(WIN_NAME, vis)
        cv2.waitKey(1)

    root.after(33, visualization_tick)  # ~30 fps

# Start visualization shortly after UI starts
root.after(100, visualization_tick)

# ================= Autonomous loop =================
def autonomous_loop():
    global RUNNING, _dyn_band_half, _dyn_obs_thresh

    state = "NAVIGATE"
    avoid_dir = None
    clear_count = 0
    avoid_phase = "TURN"
    avoid_phase_ts = time.time()

    steer_phase = "TURN"
    steer_phase_ts = time.time()

    dbg_i = 0
    last_gga_seen = 0.0

    last_cmd_sent = None
    last_cmd_time = 0.0

    # Speed estimate (from GNSS)
    prev_lat = prev_lon = None
    prev_ts = None
    speed_mps = 0.0

    # Keep last GPS error even between GNSS updates
    last_gps_err = 0.0
    last_heading = None
    last_dist_to_wp = None

    def maybe_send(cmd, now, nav_hold, turn_hold):
        nonlocal last_cmd_sent, last_cmd_time
        if cmd is None:
            return

        hold = turn_hold if cmd in ("L", "R") else nav_hold
        if last_cmd_sent is not None and cmd != last_cmd_sent:
            if (now - last_cmd_time) < hold:
                return

        if cmd == "S":
            stop()
        else:
            send(cmd)

        if cmd != last_cmd_sent:
            last_cmd_sent = cmd
            last_cmd_time = now

    while RUNNING:
        send_heartbeat()

        if MODE != "AUTO":
            time.sleep(0.1)
            continue

        with frame_lock:
            dL = None if latest_left is None else latest_left.copy()
            dR = None if latest_right is None else latest_right.copy()

        if dL is None:
            time.sleep(0.01)
            continue

        now = time.time()

        # GNSS readiness
        gps_pos_ok = (gnss_rtk.lat is not None and gnss_rtk.lon is not None)
        gga_ts = getattr(gnss_rtk, "last_gga_ts", 0.0)
        hpr_ts = getattr(gnss_rtk, "last_hpr_ts", 0.0)
        heading_ready = (hpr_ts > 0.0) and ((now - hpr_ts) < 2.0)
        gps_steer_ok = gps_pos_ok and heading_ready

        new_gga = (gga_ts > 0.0 and gga_ts != last_gga_seen)
        if new_gga:
            last_gga_seen = gga_ts

        # Speed estimate (only when new GGA)
        if gps_pos_ok and new_gga:
            if prev_lat is not None and prev_lon is not None and prev_ts is not None:
                dt = max(0.05, gga_ts - prev_ts)
                d = gnss_rtk.haversine(prev_lat, prev_lon, gnss_rtk.lat, gnss_rtk.lon)
                inst = d / dt
                speed_mps = 0.7 * speed_mps + 0.3 * inst
            prev_lat, prev_lon, prev_ts = gnss_rtk.lat, gnss_rtk.lon, gga_ts

        # Speed-aware ROI params
        dyn_band = int(clamp(BAND_BASE + BAND_GAIN_PER_MPS * speed_mps, BAND_MIN, BAND_MAX))
        dyn_thresh = float(clamp(THRESH_BASE + THRESH_GAIN_PER_MPS * speed_mps, THRESH_BASE, THRESH_MAX))
        _dyn_band_half = dyn_band
        _dyn_obs_thresh = dyn_thresh

        # Fused distances using LEFT/RIGHT cameras
        if dR is None:
            left_dist, center_dist, right_dist, wide, _meta = fused_left_center_right(dL, depth_scales[left_serial], dyn_band)
            has_obs, _eL, _eR, closest_roi = fused_edges(dL, depth_scales[left_serial], dyn_thresh)
        else:
            left_dist, center_dist, right_dist, wide, _meta = fused_left_center_right(
                dL, depth_scales[left_serial], dyn_band,
                dR, depth_scales[right_serial]
            )
            has_obs, _eL, _eR, closest_roi = fused_edges(
                dL, depth_scales[left_serial], dyn_thresh,
                dR, depth_scales[right_serial]
            )

        # Emergency stop if too close
        if min(center_dist, closest_roi) < STOP_DISTANCE:
            state = "HOLD"
            stop()
            clear_count = 0
            avoid_phase = "TURN"
            avoid_phase_ts = now
            steer_phase = "TURN"
            steer_phase_ts = now
            time.sleep(0.02)
            continue

        fq = getattr(gnss_rtk, "fix_quality", 0)
        NAV_HOLD, TURN_HOLD = quality_pacing(fq)

        # Update GPS error only when we have new GGA + valid heading
        if gps_steer_ok and new_gga:
            heading = gnss_rtk.get_heading(gnss_rtk.lat, gnss_rtk.lon)
            last_heading = heading

            wp_lat, wp_lon = (
                gnss_rtk.MISSION[gnss_rtk.waypoint_index]
                if gnss_rtk.waypoint_index < len(gnss_rtk.MISSION)
                else (gnss_rtk.lat, gnss_rtk.lon)
            )

            dist_to_wp = gnss_rtk.haversine(gnss_rtk.lat, gnss_rtk.lon, wp_lat, wp_lon)
            last_dist_to_wp = dist_to_wp

            if dist_to_wp < WAYPOINT_RADIUS:
                gnss_rtk.waypoint_index += 1
                if hasattr(gnss_rtk, "save_progress"):
                    gnss_rtk.save_progress(gnss_rtk.waypoint_index)

                if gnss_rtk.waypoint_index >= len(gnss_rtk.MISSION):
                    stop()
                    break

                wp_lat, wp_lon = gnss_rtk.MISSION[gnss_rtk.waypoint_index]
                dist_to_wp = gnss_rtk.haversine(gnss_rtk.lat, gnss_rtk.lon, wp_lat, wp_lon)
                last_dist_to_wp = dist_to_wp

            desired_bearing = gnss_rtk.bearing(gnss_rtk.lat, gnss_rtk.lon, wp_lat, wp_lon)
            last_gps_err = float(TURN_SIGN * gnss_rtk.angle_error(desired_bearing, heading))

        # Debug prints
        dbg_i += 1
        do_dbg = DEBUG_AUTO and (dbg_i % DEBUG_EVERY_N == 0)

        if do_dbg:
            print("\n----- AUTO LOOP BEGIN -----")
            print(f"state={state} two_cam={dR is not None} speed={speed_mps:.2f} band={dyn_band} thr={dyn_thresh:.2f}")
            print(f"wide={' '.join(f'{x:.2f}' for x in wide)}")
            print(f"L={left_dist:.2f} C={center_dist:.2f} R={right_dist:.2f} ROI={closest_roi:.2f} has_obs={has_obs}")
            print(f"gps_pos_ok={gps_pos_ok} heading_ready={heading_ready} gps_steer_ok={gps_steer_ok} new_gga={new_gga} fixQ={fq}")
            print(f"last_gps_err={last_gps_err:.2f} last_heading={last_heading} last_dist_to_wp={last_dist_to_wp}")

        cmd = None

        # State machine
        if state == "HOLD":
            if (not has_obs) and (center_dist > dyn_thresh):
                state = "NAVIGATE" if gps_steer_ok else "VISION_NAV"
                cmd = None
            else:
                if min(center_dist, closest_roi) > STOP_DISTANCE:
                    avoid_dir = "LEFT" if left_dist > right_dist else "RIGHT"
                    cmd = "L" if avoid_dir == "LEFT" else "R"
                else:
                    cmd = "S"

        elif not gps_steer_ok:
            # Vision-only navigation
            if has_obs and center_dist < dyn_thresh:
                avoid_dir = choose_avoid_dir(left_dist, right_dist, prev=avoid_dir)
                state = "AVOID"
                cmd = "S"
                avoid_phase = "TURN"
                avoid_phase_ts = now
            else:
                state = "VISION_NAV"
                cmd = "F"

        else:
            # GPS steering + vision weighting, unless obstacle
            if has_obs and center_dist < dyn_thresh:
                avoid_dir = choose_avoid_dir(left_dist, right_dist, prev=avoid_dir)
                state = "AVOID"
                cmd = "S"
                avoid_phase = "TURN"
                avoid_phase_ts = now
                steer_phase = "TURN"
                steer_phase_ts = now
            else:
                berr = blended_error_deg(last_gps_err, left_dist, center_dist, right_dist, dyn_thresh)
                cmd, steer_phase, steer_phase_ts = steer_cycle_cmd(berr, steer_phase, steer_phase_ts, now)
                state = "NAVIGATE"

        # AVOID: pulse turn + forward until clear
        if state == "AVOID":
            cmd, avoid_phase, avoid_phase_ts = avoid_cycle_cmd(avoid_dir, avoid_phase, avoid_phase_ts, now)

            if center_dist > dyn_thresh and not has_obs:
                clear_count += 1
                if clear_count >= CLEAR_FRAMES_REQUIRED:
                    state = "REJOIN"
                    cmd = "S"
                    clear_count = 0
            else:
                clear_count = 0

        # REJOIN: blended steering back to path
        if state == "REJOIN" and gps_steer_ok:
            berr = blended_error_deg(last_gps_err, left_dist, center_dist, right_dist, dyn_thresh)
            cmd, steer_phase, steer_phase_ts = steer_cycle_cmd(berr, steer_phase, steer_phase_ts, now)
            if abs(berr) <= REJOIN_ALIGN_DEG and cmd == "F":
                state = "NAVIGATE"

        maybe_send(cmd, now, NAV_HOLD, TURN_HOLD)

        if do_dbg:
            print("----- AUTO LOOP END -----")
            print(f"cmd={cmd} new_state={state} avoid_dir={avoid_dir} clear_count={clear_count}")
            print("--------------------------")

        # Optional log
        if gps_pos_ok and hasattr(gnss_rtk, "log_event"):
            gnss_rtk.log_event(
                gnss_rtk.lat, gnss_rtk.lon, last_heading, last_dist_to_wp, state,
                center_dist, left_dist, right_dist,
                f"FQ={fq} v={speed_mps:.2f} thr={dyn_thresh:.2f}",
                gnss_rtk.waypoint_index
            )

        time.sleep(0.02)

threading.Thread(target=autonomous_loop, daemon=True).start()

# ================= CLEAN EXIT =================
def on_close():
    global RUNNING
    RUNNING = False
    stop()
    try:
        arduino.close()
    except Exception:
        pass
    try:
        for p in pipelines.values():
            p.stop()
    except Exception:
        pass
    cv2.destroyAllWindows()
    root.destroy()

root.protocol("WM_DELETE_WINDOW", on_close)
root.mainloop()
