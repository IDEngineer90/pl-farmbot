#!/usr/bin/env python3
# Single-file: Tkinter UI + RealSense depth + RTK navigation + edge-based obstacle avoid/rejoin
# Updates in this version:
# - Uses vision until first GNHPR arrives (heading freshness gate)
# - GPS steering only changes on NEW GGA sample (stale-data protection)
# - GPS steering uses TURN+FWD cycling (prevents endless spin on noisy/delayed heading)
# - Command pacing depends on GNSS fix quality (worse quality => longer hold time)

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

SAFE_DISTANCE = 0.60
STOP_DISTANCE = 0.25
WAYPOINT_RADIUS = 0.20

MODE = "MANUAL"
RUNNING = True

# Edge-based avoid tuning
OBS_THRESHOLD = SAFE_DISTANCE
MIN_SEG_WIDTH_PX = 8
CLEAR_FRAMES_REQUIRED = 4

# >>> CHANGED: wider alignment deadband to tolerate GNSS noise
REJOIN_ALIGN_DEG = 12.0
HOLD_RELEASE_ERR_DEG = 20.0

TURN_SIGN = 1  # set -1 if GPS turn direction is reversed

# AVOID motion pattern (prevents endless spin-in-place)
AVOID_TURN_SEC = 0.6
AVOID_FWD_SEC  = 1.2

# GPS motion pattern (prevents endless spin-in-place due to noisy/delayed heading)
GPS_TURN_SEC = 0.70
GPS_FWD_SEC  = 0.70
GPS_ERR_DEADBAND_DEG = 12.0

# Debug
DEBUG_AUTO = True
DEBUG_EVERY_N = 1  # set to 5 to reduce spam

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

# ================= REALSENSE =================
pipeline = rs.pipeline()
config = rs.config()
config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
pipeline.start(config)
depth_scale = pipeline.get_active_profile().get_device().first_depth_sensor().get_depth_scale()

latest_depth = None
frame_lock = threading.Lock()

def realsense_thread():
    global latest_depth, RUNNING
    while RUNNING:
        frames = pipeline.wait_for_frames()
        df = frames.get_depth_frame()
        if not df:
            continue
        depth = np.asanyarray(df.get_data())
        with frame_lock:
            latest_depth = depth

threading.Thread(target=realsense_thread, daemon=True).start()

# ------------------- OLD obstacle info (L/C/R band) -------------------
def obstacle_info(depth_u16):
    h, w = depth_u16.shape
    top = h // 2 - 80
    bottom = h // 2 + 80

    left_zone   = depth_u16[top:bottom, 0:w // 3]
    center_zone = depth_u16[top:bottom, w // 3:2 * w // 3]
    right_zone  = depth_u16[top:bottom, 2 * w // 3:w]

    def min_dist(zone):
        valid = zone[zone > 0]
        return (np.min(valid) * depth_scale) if len(valid) else 999.0

    ld = min_dist(left_zone)
    cd = min_dist(center_zone)
    rd = min_dist(right_zone)

    return ld, cd, rd, top, bottom, h, w, depth_u16

# ------------------- Middle ROI edges (middle line, middle third) -------------------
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

def middle_roi_edges(depth_u16: np.ndarray, obs_threshold_m: float, min_seg_width_px: int = 6):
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

# ================= UI =================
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

frame = tk.Frame(root)
frame.pack(pady=10)
precision_state = {"on": False}

def toggle_precision():
    precision_state["on"] = not precision_state["on"]
    send("P")  # Arduino toggles internally
    prec_btn.config(text=f"Precision: {'ON' if precision_state['on'] else 'OFF'}")

prec_btn = tk.Button(root, text="Precision: OFF", width=25, command=toggle_precision)
prec_btn.pack(pady=5)

tk.Button(frame, text="Forward", width=10, command=lambda: send("F")).grid(row=0, column=1)
tk.Button(frame, text="Left",    width=10, command=lambda: send("L")).grid(row=1, column=0)
tk.Button(frame, text="Stop",    width=10, command=stop).grid(row=1, column=1)
tk.Button(frame, text="Right",   width=10, command=lambda: send("R")).grid(row=1, column=2)
tk.Button(frame, text="Back",    width=10, command=lambda: send("B")).grid(row=2, column=1)

def key(event):
    if MODE != "MANUAL":
        return
    if event.char == 'w': send("F")
    if event.char == 's': send("B")
    if event.char == 'a': send("L")
    if event.char == 'd': send("R")
    if event.char == 'x': stop()
    if event.char == 'p': toggle_precision()

root.bind("<Key>", key)

# ================= Visualization =================
def visualization_thread():
    global RUNNING
    while RUNNING:
        with frame_lock:
            depth = None if latest_depth is None else latest_depth.copy()
        if depth is None:
            time.sleep(0.01)
            continue

        ld, cd, rd, top, bottom, h, w, depth_u16 = obstacle_info(depth)

        depth_8u = cv2.convertScaleAbs(depth_u16, alpha=0.03)
        vis = cv2.applyColorMap(depth_8u, cv2.COLORMAP_JET)

        cv2.rectangle(vis, (0, top), (w, bottom), (0, 255, 0), 2)
        cv2.line(vis, (w // 3, 0), (w // 3, h), (255, 255, 255), 2)
        cv2.line(vis, (2 * w // 3, 0), (2 * w // 3, h), (255, 255, 255), 2)

        has_obs, le, re, closest_roi, xL, xR = middle_roi_edges(
            depth_u16, obs_threshold_m=OBS_THRESHOLD, min_seg_width_px=MIN_SEG_WIDTH_PX
        )
        cv2.line(vis, (xL, 0), (xL, h), (255, 255, 255), 1)
        cv2.line(vis, (xR, 0), (xR, h), (255, 255, 255), 1)

        if has_obs and le is not None and re is not None:
            cv2.line(vis, (le, 0), (le, h), (0, 0, 255), 2)
            cv2.line(vis, (re, 0), (re, h), (0, 0, 255), 2)

        gps_pos_ok = (gnss_rtk.lat is not None and gnss_rtk.lon is not None)
        hpr_ts = getattr(gnss_rtk, "last_hpr_ts", 0.0)
        heading_ready = (hpr_ts > 0.0)

        fq = getattr(gnss_rtk, "fix_quality", 0)
        cv2.putText(vis, f"L:{ld:.2f} C:{cd:.2f} R:{rd:.2f} ROI:{closest_roi:.2f}  GPS:{gps_pos_ok} HPR:{heading_ready} FQ:{fq}",
                    (20, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0,255,255), 2)

        cv2.imshow("Depth Navigation", vis)
        if cv2.waitKey(1) & 0xFF == 27:
            RUNNING = False
            break

threading.Thread(target=visualization_thread, daemon=True).start()

# ================= Auto control helpers =================
def choose_avoid_dir(left_dist, right_dist, err=None, prev=None):
    margin = 0.05
    if left_dist > right_dist + margin:
        return "LEFT"
    if right_dist > left_dist + margin:
        return "RIGHT"
    if prev in ("LEFT", "RIGHT"):
        return prev
    if err is not None:
        return "RIGHT" if err > 0 else "LEFT"
    return "RIGHT"

def avoid_cycle_cmd(avoid_dir, avoid_phase, avoid_phase_ts, now):
    """TURN -> FWD -> TURN -> ..."""
    if avoid_phase == "TURN":
        cmd = "L" if avoid_dir == "LEFT" else "R"
        if now - avoid_phase_ts >= AVOID_TURN_SEC:
            return cmd, "FWD", now
        return cmd, "TURN", avoid_phase_ts
    else:
        cmd = "F"
        if now - avoid_phase_ts >= AVOID_FWD_SEC:
            return cmd, "TURN", now
        return cmd, "FWD", avoid_phase_ts

def gps_cycle_cmd(err, gps_phase, gps_phase_ts, now):
    """GPS steering: pulse-turn then pulse-forward to avoid endless spin on noisy/delayed heading."""
    #print(f"---err=({err},{ gps_phase}) gps_phase_ts={gps_phase_ts} GPS_ERR_DEADBAND_DEG={GPS_ERR_DEADBAND_DEG} GPS_TURN_SEC={GPS_TURN_SEC} err={err:.2f}")
    if err is None:
        return None, gps_phase, gps_phase_ts

    if abs(err) <= GPS_ERR_DEADBAND_DEG:
        return "F", "FWD", now

    if gps_phase == "TURN":
        cmd = "R" if err > 0 else "L"
        if now - gps_phase_ts >= GPS_TURN_SEC:
            return cmd, "FWD", now
        return cmd, "TURN", gps_phase_ts
    else:
        cmd = "F"
        if now - gps_phase_ts >= GPS_FWD_SEC:
            return cmd, "TURN", now
        return cmd, "FWD", gps_phase_ts

def quality_pacing(fix_quality: int):
    """
    Returns (nav_hold_sec, turn_hold_sec).
    Worse GNSS => slower command changes.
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

def compute_cmd(state, gps_steer_ok, has_obs, closest_roi, center_dist, left_dist, right_dist,
                err, avoid_dir, clear_count, avoid_phase, avoid_phase_ts,
                gps_phase, gps_phase_ts, now, allow_gps_update):
    if state == "STOP":
        return "STOP", "S", avoid_dir, clear_count, avoid_phase, avoid_phase_ts, gps_phase, gps_phase_ts

    if state == "HOLD":
        if gps_steer_ok:
            if (not has_obs) and abs(err) < HOLD_RELEASE_ERR_DEG and center_dist > SAFE_DISTANCE:
                return "NAVIGATE", None, avoid_dir, 0, "TURN", now, "TURN", now
        else:
            if (not has_obs) and center_dist > SAFE_DISTANCE:
                return "VISION_NAV", None, avoid_dir, 0, "TURN", now, "TURN", now

        if min(center_dist, closest_roi) > STOP_DISTANCE:
            d = "LEFT" if left_dist > right_dist else "RIGHT"
            return "HOLD", ("L" if d == "LEFT" else "R"), d, 0, "TURN", now, "TURN", now
        return "HOLD", "S", avoid_dir, 0, "TURN", now, "TURN", now

    # If GPS steering not ready => vision-only
    if not gps_steer_ok:
        if state in ("NAVIGATE", "REJOIN"):
            state = "VISION_NAV"

        if state == "VISION_NAV":
            if has_obs:
                d = choose_avoid_dir(left_dist, right_dist, prev=avoid_dir)
                return "AVOID", "S", d, 0, "TURN", now, "TURN", now
            return "VISION_NAV", "F", avoid_dir, 0, "TURN", now, "TURN", now

        if state == "AVOID":
            cmd, avoid_phase, avoid_phase_ts = avoid_cycle_cmd(avoid_dir, avoid_phase, avoid_phase_ts, now)
            if not has_obs:
                clear_count += 1
                if clear_count >= CLEAR_FRAMES_REQUIRED:
                    return "VISION_NAV", "S", avoid_dir, 0, "TURN", now, "TURN", now
            else:
                clear_count = 0
            return "AVOID", cmd, avoid_dir, clear_count, avoid_phase, avoid_phase_ts, "TURN", now

        return "VISION_NAV", "S", avoid_dir, 0, "TURN", now, "TURN", now

    # GPS steering is available
    if state == "VISION_NAV":
        return "NAVIGATE", "S", avoid_dir, 0, "TURN", now, "TURN", now

    if state == "NAVIGATE":
        if has_obs:
            d = choose_avoid_dir(left_dist, right_dist, err=err, prev=avoid_dir)
            return "AVOID", "S", d, 0, "TURN", now, "TURN", now

        # Only change GPS steering when NEW GGA sample arrived
        if not allow_gps_update:
            return "NAVIGATE", None, avoid_dir, 0, "TURN", now, gps_phase, gps_phase_ts

        cmd, gps_phase, gps_phase_ts = gps_cycle_cmd(err, gps_phase, gps_phase_ts, now)
        return "NAVIGATE", cmd, avoid_dir, 0, "TURN", now, gps_phase, gps_phase_ts

    if state == "AVOID":
        cmd, avoid_phase, avoid_phase_ts = avoid_cycle_cmd(avoid_dir, avoid_phase, avoid_phase_ts, now)
        if not has_obs:
            clear_count += 1
            if clear_count >= CLEAR_FRAMES_REQUIRED:
                return "REJOIN", "S", avoid_dir, 0, "TURN", now, "TURN", now
        else:
            clear_count = 0
        return "AVOID", cmd, avoid_dir, clear_count, avoid_phase, avoid_phase_ts, "TURN", now

    if state == "REJOIN":
        if has_obs:
            # still blocked, keep avoiding
            d = choose_avoid_dir(left_dist, right_dist, err=err, prev=avoid_dir)
            return "AVOID", "S", d, 0, "TURN", now, "TURN", now

        if not allow_gps_update:
            return "REJOIN", None, avoid_dir, 0, "TURN", now, gps_phase, gps_phase_ts

        cmd, gps_phase, gps_phase_ts = gps_cycle_cmd(err, gps_phase, gps_phase_ts, now)
        # If we are roughly aligned and forward, we can drop back to NAVIGATE
        if cmd == "F" and abs(err) <= REJOIN_ALIGN_DEG:
            return "NAVIGATE", "F", avoid_dir, 0, "TURN", now, gps_phase, gps_phase_ts
        return "REJOIN", cmd, avoid_dir, 0, "TURN", now, gps_phase, gps_phase_ts

    return "NAVIGATE", "S", avoid_dir, 0, "TURN", now, "TURN", now

# ================= Autonomous loop (with BEGIN/END debug prints) =================
def autonomous_loop():
    global RUNNING
    state = "NAVIGATE"
    avoid_dir = None
    clear_count = 0
    avoid_phase = "TURN"
    avoid_phase_ts = time.time()

    gps_phase = "TURN"
    gps_phase_ts = time.time()

    dbg_i = 0

    # NEW: GNSS freshness gating + pacing
    last_gga_seen = 0.0
    last_cmd_sent = None
    last_cmd_time = 0.0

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
            depth = None if latest_depth is None else latest_depth.copy()
        if depth is None:
            time.sleep(0.01)
            continue

        left_dist, center_dist, right_dist, *_ = obstacle_info(depth)
        has_obs, le, re, closest_roi, xL, xR = middle_roi_edges(
            depth, obs_threshold_m=OBS_THRESHOLD, min_seg_width_px=MIN_SEG_WIDTH_PX
        )

        # Emergency stop if too close
        if min(center_dist, closest_roi) < STOP_DISTANCE:
            state = "HOLD"
            stop()
            clear_count = 0
            avoid_phase = "TURN"
            avoid_phase_ts = time.time()
            gps_phase = "TURN"
            gps_phase_ts = time.time()
            time.sleep(0.02)
            continue

        now = time.time()

        # GNSS readiness:
        gps_pos_ok = (gnss_rtk.lat is not None and gnss_rtk.lon is not None)

        # Use vision until first GNHPR exists (and is fresh)
        gga_ts = getattr(gnss_rtk, "last_gga_ts", 0.0)
        hpr_ts = getattr(gnss_rtk, "last_hpr_ts", 0.0)
        heading_ready = (hpr_ts > 0.0) and ((now - hpr_ts) < 2.0)

        gps_steer_ok = gps_pos_ok and heading_ready

        # detect new GGA sample
        new_gga = (gga_ts > 0.0 and gga_ts != last_gga_seen)
        if new_gga:
            last_gga_seen = gga_ts

        # quality-based pacing
        fq = getattr(gnss_rtk, "fix_quality", 0)
        NAV_HOLD, TURN_HOLD = quality_pacing(fq)

        # Compute GPS err only if steering is ready AND new sample arrived
        err = 0.0
        heading = None
        dist_to_wp = None
        wp_lat = wp_lon = None
        desired_bearing = None

        if gps_steer_ok and new_gga:
            heading = gnss_rtk.get_heading(gnss_rtk.lat, gnss_rtk.lon)

            wp_lat, wp_lon = (
                gnss_rtk.MISSION[gnss_rtk.waypoint_index]
                if gnss_rtk.waypoint_index < len(gnss_rtk.MISSION)
                else (gnss_rtk.lat, gnss_rtk.lon)
            )

            dist_to_wp = gnss_rtk.haversine(gnss_rtk.lat, gnss_rtk.lon, wp_lat, wp_lon)

            if dist_to_wp < WAYPOINT_RADIUS:
                gnss_rtk.waypoint_index += 1
                if hasattr(gnss_rtk, "save_progress"):
                    gnss_rtk.save_progress(gnss_rtk.waypoint_index)

                if gnss_rtk.waypoint_index >= len(gnss_rtk.MISSION):
                    state = "STOP"
                    stop()
                    break

                wp_lat, wp_lon = gnss_rtk.MISSION[gnss_rtk.waypoint_index]
                dist_to_wp = gnss_rtk.haversine(gnss_rtk.lat, gnss_rtk.lon, wp_lat, wp_lon)

            desired_bearing = gnss_rtk.bearing(gnss_rtk.lat, gnss_rtk.lon, wp_lat, wp_lon)
            err = TURN_SIGN * gnss_rtk.angle_error(desired_bearing, heading)

        prev_state = state

        dbg_i += 1
        do_dbg = DEBUG_AUTO and (dbg_i % DEBUG_EVERY_N == 0)

        if do_dbg:
            #print("\n----- AUTO LOOP BEGIN -----")
            #print(f"state={state} gps_pos_ok={gps_pos_ok} heading_ready={heading_ready} gps_steer_ok={gps_steer_ok}")
            #print(f"fix_quality={fq} NAV_HOLD={NAV_HOLD:.2f}s TURN_HOLD={TURN_HOLD:.2f}s new_gga={new_gga}")
            #print(f"has_obs={has_obs} closest_roi={closest_roi:.2f} center_dist={center_dist:.2f} L={left_dist:.2f} R={right_dist:.2f}")
            #print(f"avoid_dir={avoid_dir} clear_count={clear_count} avoid_phase={avoid_phase} gps_phase={gps_phase}")
            #print(f"lat={gnss_rtk.lat} lon={gnss_rtk.lon} wp_i={gnss_rtk.waypoint_index}")
            #print(f"wp=({wp_lat},{wp_lon}) dist_to_wp={dist_to_wp} heading={heading} bearing={desired_bearing} err={err:.2f}")
            
            if gps_steer_ok and new_gga:
                print(f"wp=({wp_lat}last,{wp_lon}) dist_to_wp={dist_to_wp} heading={heading} bearing={desired_bearing} err={err:.2f}")
            
            #if gps_pos_ok:
            #    print(f"lat={gnss_rtk.lat} lon={gnss_rtk.lon} wp_i={gnss_rtk.waypoint_index}")
            #if gps_steer_ok and new_gga:
            #    print(f"wp=({wp_lat}last,{wp_lon}) dist_to_wp={dist_to_wp} heading={heading} bearing={desired_bearing} err={err:.2f}")
            #else:
                #print("GPS steering skipped (need new GGA AND fresh GNHPR). Using vision logic or holding previous cmd.")

        # allow_gps_update means: in NAVIGATE/REJOIN, we are allowed to change gps steering this cycle
        allow_gps_update = bool(new_gga)

        state, cmd, avoid_dir, clear_count, avoid_phase, avoid_phase_ts, gps_phase, gps_phase_ts = compute_cmd(
            state, gps_steer_ok, has_obs, closest_roi, center_dist, left_dist, right_dist,
            err, avoid_dir, clear_count, avoid_phase, avoid_phase_ts,
            gps_phase, gps_phase_ts, now, allow_gps_update
        )

        # On entering AVOID: reset cycles
        if prev_state != "AVOID" and state == "AVOID":
            avoid_phase = "TURN"
            avoid_phase_ts = now
            clear_count = 0
            gps_phase = "TURN"
            gps_phase_ts = now
            stop()

        # Apply output with quality-based pacing
        maybe_send(cmd, now, NAV_HOLD, TURN_HOLD)

        #if do_dbg:
            #print("----- AUTO LOOP END -----")
            #print(f"new_state={state} cmd={cmd}")
            #print(f"last_cmd_sent={last_cmd_sent} cmd_age={(now-last_cmd_time):.2f}s")
            #print("--------------------------")

        # Optional log
        if gps_pos_ok and hasattr(gnss_rtk, "log_event"):
            gnss_rtk.log_event(
                gnss_rtk.lat, gnss_rtk.lon, heading, dist_to_wp, state,
                center_dist, left_dist, right_dist,
                f"FQ={fq}",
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
        pipeline.stop()
    except Exception:
        pass
    cv2.destroyAllWindows()
    root.destroy()

root.protocol("WM_DELETE_WINDOW", on_close)
root.mainloop()