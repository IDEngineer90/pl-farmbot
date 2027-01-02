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
# ? "Run AR4 Dig Sequence" button: calls ar4_home_789_run.py's homing() +
#   move_ext_axes_steps()/move_ext_axis_steps() (own file, own serial
#   connection to the Teensy) to home then jog J7+J8 (25000/500 steps)
#   and J9 (1000 steps) into dig position, then send("3") to the base
#   Arduino to activate the third motor. Runs in a background thread so
#   it doesn't block the UI.

import asyncio
import hashlib
import os
import threading
import numpy as np
import pyrealsense2 as rs
import cv2
import tkinter as tk
import time
import serial
# GNSS opens serial at import time. Explicit bench opt-in only.
if os.getenv("ROVER_RTAB_RGBD")=="1" and os.getenv("ROVER_GNSS_VO")=="1":
    raise RuntimeError("conflicting localization sources")
from phase4_bridge import MotionWindow
import localization_producer
import planting_sequence
import serial_ports
from mission_tracker import MissionTracker
from rtk_mission import Policy as RtkPolicy, RtkMission, PulseWindow as RtkPulseWindow, depth_check as rtk_depth_check
from pathlib import Path
import fcntl
from fault_log import log_fault


class _GNSSDisabled:
    """Stand-in for the gnss_rtk module while the GPS is out of service.
    RTK missions refuse to start when the receiver is unavailable.
    Manual steering and the independent mapped executor remain separate."""
    lat = None
    lon = None
    last_gga_ts = 0.0
    last_hpr_ts = 0.0
    fix_quality = 0
    sats = 0
    hdop = None

    @staticmethod
    def haversine(lat1, lon1, lat2, lon2):
        return 0.0

    @staticmethod
    def bearing(lat1, lon1, lat2, lon2):
        return 0.0

    @staticmethod
    def angle_error(target, current):
        return 0.0

    @staticmethod
    def get_heading(lat_v, lon_v):
        return None


gnss_rtk = _GNSSDisabled()
_sensor_worker = None
if os.getenv("ROVER_GNSS_VO") == "1":
    try:
        import gnss_rtk
    except Exception as exc:
        print("GNSS unavailable:", exc)

# ================= CONFIG =================
ARDUINO_BAUD = int(os.environ.get("ARDUINO_BAUD", "115200"))

# Auto-detected (the Arduino identifies itself with "PLBASE" - see the
# 'I' case in IDGPMotorAccelWithDigger.ino), not a fixed /dev/ttyUSBx:
# that numbering isn't stable across reboots/replugs (see
# serial_ports.py). Set the ARDUINO_PORT env var to pin it if
# auto-detection ever picks wrong.
ARDUINO_PORT = serial_ports.find_arduino_port(baud=ARDUINO_BAUD)

BASE_SAFE_DISTANCE = 0.60
STOP_DISTANCE = 0.25
WAYPOINT_RADIUS = 0.20

from obstacle_stop import should_emergency_stop, ObstacleDebouncer, is_frame_stale

# camera_sections_4 takes the MINIMUM valid pixel per zone, so a single
# noisy/near-zero pixel in one frame can trip should_emergency_stop() on
# its own - require it to persist for a few consecutive visualization_tick()
# calls (~100ms at 33ms/tick) before actually stopping manual/bridge
# driving, so a one-frame sensor glitch doesn't jiggle the robot to a stop.
OBSTACLE_STOP_DEBOUNCE_TICKS = 3
_obstacle_debouncer = ObstacleDebouncer(OBSTACLE_STOP_DEBOUNCE_TICKS)

# Sticky obstacle-trip flag for platform_drive_timed's local controller
# (see TimedDrive/_timed_drive_is_safe below): a plain "drive" pulse has no
# background renewal loop to defeat the obstacle stop above, but a
# TimedDrive does - without this, it would just renew the pulse again on
# its very next cycle and undo the obstacle stop. Set the instant the
# debounced check trips; only cleared by a fresh drive/drive_timed command
# (an explicit new request), never automatically once the obstacle clears -
# "a stopped or interrupted movement must remain canceled".
_obstacle_tripped_event = threading.Event()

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

# timeout=0.3, not the original 1.0 - bounds how long _poll_arduino_watchdog's
# readline() can hold _serial_lock (shared with every send()/stop()/
# send_heartbeat() write) when a reply is slow/missing (e.g. v1 firmware,
# which never replies to the JSON get_status query at all). 0.3s is still
# generous for a microcontroller reply over a local USB connection.
arduino = serial.Serial(ARDUINO_PORT, ARDUINO_BAUD, timeout=0.3, write_timeout=0.2)
time.sleep(2)

last_cmd = None
last_heartbeat = 0.0

# ================= MAINTENANCE MODE (robot_firmware plugin) =================
# Lets the robot_firmware Hermes plugin flash new firmware onto this base
# Arduino without a second, competing serial.Serial() open on the same
# port (the exact hazard this file's own header rejects elsewhere). While
# True, "drive"/"stop"/"third_motor"/"set_precision" are refused outright
# instead of being queued/best-effort'd - robot_firmware's own design
# requires movement to be IMPOSSIBLE, not just discouraged, for the
# duration of a flash. enter_maintenance closes `arduino`; exit_maintenance
# reopens it at the same ARDUINO_PORT path and hands control back.
#
# _serial_lock is the single choke point every arduino.write() in this
# file goes through (send/stop/send_heartbeat), and the same lock
# enter_maintenance/exit_maintenance hold while flipping maintenance_mode
# and closing/reopening `arduino`. Without that, autonomous_loop()'s
# background thread - which calls send_heartbeat() every ~0.2s completely
# independently of this handshake - would throw on the next write to a
# closed `arduino` the instant enter_maintenance() closes it, permanently
# killing that thread (reopening the port in exit_maintenance does NOT
# restart it). An RLock (not a plain Lock) because enter_maintenance()
# calls stop() while already holding the lock.
maintenance_mode = False
_serial_lock = threading.RLock()
_native_rgbd = os.getenv("ROVER_RTAB_RGBD") == "1"
_first_map_live = os.getenv("ROVER_FIRST_MAP_LIVE") == "1"
# Local console latch: never set/released by an HTTP or agent request.
_local_manual_override = False
_local_direct_recovery = False  # only local console changes this
_camera_start_error = None


def _survey_sector_clearance():
    # The operator reviews the optical-camera sector distance separately
    # from the verified body swept-volume margin.
    from mapping.first_map import read
    from pathlib import Path
    try:
        env = read(Path(os.environ.get("ROVER_PROJECT_DIR", ".")) / "autonomy_envelope.json")
        return _handle_control_command({"cmd": "check_clearance", "clearance_m": env["first_map_clearance_m"]})
    except (OSError, ValueError, KeyError, TypeError):
        return {"state": "unknown"}


def _scan_hold():
    # Both the plugin and bridge must see the same persistent marker.
    # Missing is the only unlocked state. Unreadable files fail closed.
    try:
        value = (localization_producer.runtime() / "arm_scan_hold.json").read_text()
        scan_id = json.loads(value)["scan_id"]
        return scan_id if isinstance(scan_id, str) and scan_id else "invalid"
    except FileNotFoundError:
        return None
    except Exception:
        return "invalid"


def _scan_status():
    with _serial_lock:
        return {"scan_hold": _scan_hold(), "camera_serial": left_serial,
                "drive_pending": bool(globals().get("_rtk_session") is not None or _motion.owner or
                    (_active_timed_drive and _active_timed_drive.is_alive()) or
                    _manual_pulse.deadline > time.monotonic() or _drive_pulse.deadline > time.monotonic())}


def send(cmd: str):
    """Send ONLY if changed (prevents Arduino accel reset)."""
    global last_cmd
    with _serial_lock:
        if _local_manual_override and cmd not in ("S", "X"):
            return
        if globals().get("_rtk_session") is not None:
            stop("rtk_manual_override")
            if cmd != "X":
                return
        if maintenance_mode or globals().get("_rtk_stop_failed", False) or (cmd not in ("S", "X") and _scan_hold()):
            return
        if (_first_map_live or os.getenv("ROVER_RTK_MISSION_LIVE")=="1") and cmd in ("U", "D", "1", "2", "3"):
            stop("first_map_auxiliary_interlock")
            return
        if _native_rgbd and cmd in ("F", "B", "L", "R"):
            stop("native_mapping_requires_reviewed_phase4")
            return
        if globals().get("_metric") is not None and _metric.active:
            return  # metric job owns wheel/auxiliary commands; stop() still works
        if _motion.owner:
            stop("manual_override")
            if cmd != "X":
                return
        _motion.invalidate()
        if cmd != last_cmd:
            arduino.write((cmd + "\n").encode())
            last_cmd = cmd
            print(f"{time.time():.3f} >> {cmd}")
            _log_motion_event("send", cmd=cmd)

def stop(reason="unspecified"):
    """Stop only once. `reason` is diagnostic-only (which caller decided
    to stop and why - obstacle, explicit stop, mode toggle, maintenance,
    a timed-drive deadline/cancel/unsafe-check, etc.) - logged so a stop
    can be traced back to its cause after the fact."""
    global last_cmd, _rtk_activation_grant, _rtk_stop_failed
    with _serial_lock:
        _rtk_activation_grant=None
        manual_pulse = globals().get("_manual_pulse")
        if manual_pulse is not None:
            manual_pulse.cancel()
        if globals().get("_rtk_session") is not None:
            _rtk_finish(reason, pause=True)
            return
        if maintenance_mode:
            return
        _motion.invalidate()
        metric = globals().get("_metric")
        if metric is not None and metric.active:
            metric.cancel()
        if last_cmd != "S" or (metric is not None and metric.active):
            try:
                if globals().get("_local_manual_override",False):
                    _manual_stop_outputs()
                else:
                    if arduino.write(b"S\n")!=2:
                        raise OSError("short stop write")
                    last_cmd = "S"
            except Exception:
                _rtk_stop_failed=True
                raise
            print(f"{time.time():.3f} >> S  (reason={reason})")
            _log_motion_event("stop", reason=reason)

def _write_navigation(code):
    global last_cmd
    if _local_manual_override or _scan_hold():
        stop("manual_override_or_arm_scan_hold")
        return
    if code != last_cmd:
        arduino.write((code + "\n").encode())
        last_cmd = code
        _log_motion_event("send", cmd=code)


_motion = MotionWindow(_serial_lock, lambda reason: stop(reason), _write_navigation)


# Arduino's own comms watchdog trips at WATCHDOG_TIMEOUT_MS=1000ms - a gap
# this much beyond the intended ~0.2s cadence means autonomous_loop()'s
# thread was delayed (GC pause, _serial_lock contention from the watchdog
# poll, etc.) and is worth knowing about well before it could ever get
# close to actually tripping the Arduino's watchdog.
HEARTBEAT_DELAY_WARN_S = 0.5

def send_heartbeat():
    """Heartbeat without breaking command de-bounce."""
    global last_heartbeat
    with _serial_lock:
        if maintenance_mode or globals().get("_rtk_stop_failed", False):
            return
        gap = time.time() - last_heartbeat
        if gap > 0.2:
            if gap > HEARTBEAT_DELAY_WARN_S:
                _log_motion_event("heartbeat_delayed", gap_s=round(gap, 3))
            arduino.write(b"H\n")
            last_heartbeat = time.time()

def enter_maintenance():
    global arduino, maintenance_mode
    with _serial_lock:
        if maintenance_mode:
            return {"msg": "ack", "already": True, "port": ARDUINO_PORT}
        # Two independently-moving things share this one Arduino: the
        # wheels (stopped by "S", via stop()) and the third motor/auger
        # (stopped by "X" - see platform_third_motor's bridge handler,
        # which schedules a threading.Timer to send "X" after its pulse).
        # stop() alone leaves the auger running if a pulse is in flight -
        # closing the port right after would also silently cancel that
        # Timer's "X" (send()'s maintenance_mode no-op, by design, drops
        # it once this flag flips), so both motors must be stopped HERE,
        # explicitly, before the port closes - not left to a scheduled
        # callback that maintenance mode itself would then suppress.
        stop(reason="enter_maintenance")  # wheels - reentrant, safe under the same lock
        send("X")   # third motor/auger - same reasoning, same lock
        # Also drop any pending drive-pulse renewal/timed-drive controller -
        # otherwise a drive command right after exit_maintenance() would see
        # a stale deadline and treat it as already running, cutting the real
        # new pulse's window short (or reporting a confusing duration), and
        # a still-running TimedDrive would keep trying to renew against a
        # closed port.
        _cancel_active_timed_drive()
        _drive_pulse.cancel()
        arduino.close()
        maintenance_mode = True
        return {"msg": "ack", "port": ARDUINO_PORT}

def exit_maintenance():
    global arduino, maintenance_mode
    with _serial_lock:
        if not maintenance_mode:
            return {"msg": "ack", "already": True}
        arduino = serial.Serial(ARDUINO_PORT, ARDUINO_BAUD, timeout=0.3, write_timeout=0.2)
        time.sleep(2)  # holds _serial_lock for the settle - autonomous_loop()'s heartbeat just waits, doesn't crash
        maintenance_mode = False
        return {"msg": "ack"}

# ================= AR4 DIG / SEEDLING SEQUENCES =================
# The actual sequence logic (homing, dig moves, .ar4 program execution,
# seedling find/grab) now lives in planting_sequence.py - these just
# spawn it in a background thread so it doesn't block the Tk UI, passing
# this file's send() through since the digger's third motor is on the
# base Arduino connection PL3.7.py owns, not the Teensy.
def start_ar4_homing():
    """Kick off planting_sequence.run_ar4_homing() in the background so
    it doesn't block the Tk UI thread. Applies calibration + homes all
    AR4 axes - press this at least once per Teensy power-up/USB
    reconnect before running the seedling program (which no longer
    homes itself - see run_ar4_homing()'s docstring)."""
    if _local_manual_override or os.getenv("ROVER_RTK_MISSION_LIVE") == "1" or globals().get("_rtk_session") is not None or _scan_hold() or _first_map_live or os.getenv("ROVER_PHASE4_LIVE") == "1":
        stop("local_arm_request")
        print("Disable phase 4 live mode before using legacy arm programs")
        return
    threading.Thread(target=planting_sequence.run_ar4_homing, daemon=True).start()


def start_dig_sequence():
    """Kick off planting_sequence.run_ar4_dig_sequence() in the
    background so it doesn't block the Tk UI thread while the AR4
    homes/moves."""
    if _local_manual_override or os.getenv("ROVER_RTK_MISSION_LIVE") == "1" or globals().get("_rtk_session") is not None or _scan_hold() or _first_map_live or os.getenv("ROVER_PHASE4_LIVE") == "1":
        stop("local_arm_request")
        print("Disable phase 4 live mode before using legacy arm programs")
        return
    threading.Thread(target=planting_sequence.run_ar4_dig_sequence, args=(send,), daemon=True).start()


def start_ar4_seedling_program():
    """Kick off planting_sequence.run_ar4_seedling_program() in the
    background so it doesn't block the Tk UI thread."""
    if _local_manual_override or os.getenv("ROVER_RTK_MISSION_LIVE") == "1" or globals().get("_rtk_session") is not None or _scan_hold() or _first_map_live or os.getenv("ROVER_PHASE4_LIVE") == "1":
        stop("local_arm_request")
        print("Disable phase 4 live mode before using legacy arm programs")
        return
    threading.Thread(target=planting_sequence.run_ar4_seedling_program,
                      args=(send, get_latest_eye_in_hand_frame), daemon=True).start()


def start_ar4_seedling_program_hardcoded():
    """Kick off planting_sequence.run_ar4_seedling_program_hardcoded() in
    the background - same 10 moves as 1.ar4, hardcoded instead of loaded
    from the file (see that function's docstring for why)."""
    if _local_manual_override or os.getenv("ROVER_RTK_MISSION_LIVE") == "1" or globals().get("_rtk_session") is not None or _scan_hold() or _first_map_live or os.getenv("ROVER_PHASE4_LIVE") == "1":
        stop("local_arm_request")
        print("Disable phase 4 live mode before using legacy arm programs")
        return
    threading.Thread(target=planting_sequence.run_ar4_seedling_program_hardcoded,
                      args=(send, get_latest_eye_in_hand_frame), daemon=True).start()

# ================= REALSENSE (1 or 2 cameras) =================
try:
    ctx = rs.context()
    devs = ctx.query_devices()
    serials_all = [d.get_info(rs.camera_info.serial_number) for d in devs]
except Exception as exc:
    serials_all = []
    _camera_start_error = str(exc)
if not serials_all:
    _camera_start_error = _camera_start_error or "No RealSense cameras detected"
    print("Camera unavailable — local console remains available:", _camera_start_error)

# Use up to 2 cameras
serials = serials_all[:2]
print("Detected RealSense serials:", serials)

# IMPORTANT: serial ending with 3601 is RIGHT camera
RIGHT_SUFFIX = "3601"

def order_serials_left_right(serial_list):
    if not serial_list:
        return None, None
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

def start_camera(serial_num, enable_color=False, enable_infrared=False):
    pipe = rs.pipeline()
    cfg = rs.config()
    cfg.enable_device(serial_num)
    cfg.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
    if enable_color:
        cfg.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
    if enable_infrared:
        # Same 640x480@30 profile as depth so both land in one
        # wait_for_frames() call, synchronized - no second pipeline.
        cfg.enable_stream(rs.stream.infrared, 1, 640, 480, rs.format.y8, 30)
    profile = pipe.start(cfg)
    depth_sensor = profile.get_device().first_depth_sensor()
    scale = depth_sensor.get_depth_scale()
    if enable_infrared:
        # Mapping/RTAB-Map's IR-feature tracking would otherwise see the
        # projected dot pattern as spurious texture - see mapping/README.md's
        # "IR emitter enabled: Off to avoid tracking projected dots". Only
        # touched when the mapping feed is actually in use (ROVER_RTAB_FEED=1);
        # ordinary obstacle-detection-only runs keep the emitter on,
        # unchanged. Depth quality under emitter-off has NOT been bench
        # validated against obstacle detection on this robot - see
        # mapping/README.md's commissioning note.
        depth_sensor.set_option(rs.option.emitter_enabled, 0)
    return pipe, scale

# LEFT also doubles as the eye-in-hand camera (this robot has exactly one
# RealSense, mounted at J6). It runs DEPTH-ONLY here, same as before this
# was ever shared with planting_sequence.py - two earlier attempts at
# sharing it both stalled the obstacle-avoidance feed:
#   1. capture_eye_in_hand_frame() opening its own second pipeline on the
#      same device -> "Device or resource busy" (RealSense won't stream
#      one physical camera from two pipelines at once).
#   2. Keeping color enabled continuously on this shared pipeline so
#      get_latest_eye_in_hand_frame() could just read a cached frame ->
#      the display was stuck from startup even before any AR4/detection
#      code ran, which points at simply requesting both depth+color
#      together exceeding this Pi's USB bandwidth for wait_for_frames()
#      to keep up - not a processing-cost problem, since it happened
#      regardless of whether align/color-extract work was ever done.
# So color is now only ever added ON DEMAND: get_latest_eye_in_hand_frame()
# briefly stops this pipeline, restarts it with color added, grabs one
# frame, then restores it to depth-only - see camera_reconfig_lock below
# for how that's kept safe against realsense_thread()'s own reads.
# Read once, up front - decides both whether LEFT opens with a synchronized
# IR stream (and emitter disabled) below, and whether realsense_thread()
# grabs/offers that IR frame later. Re-reading the env var in both places
# could observe two different values if something changed it mid-startup.
_mapping_feed_enabled = os.getenv("ROVER_RTAB_FEED") == "1" or _native_rgbd

scL = None
align_left = None
if left_serial is not None:
    try:
        pL, scL = start_camera(left_serial, enable_color=False, enable_infrared=_mapping_feed_enabled)
        pipelines[left_serial] = pL
        depth_scales[left_serial] = scL
        align_left = rs.align(rs.stream.color)
        if right_serial is not None:
            pR, scR = start_camera(right_serial)
            pipelines[right_serial] = pR
            depth_scales[right_serial] = scR
    except Exception as exc:
        _camera_start_error = str(exc)
        for pipe in pipelines.values():
            try:
                pipe.stop()
            except Exception:
                pass
        pipelines.clear()
        depth_scales.clear()
        print("Camera startup failed; automation unavailable:", exc)
if _camera_start_error is not None:
    # Reject agent movement on a camera-less boot. Recovery is local only.
    _local_manual_override = True

latest_left = None
latest_right = None
latest_metric_ts = None
latest_left_intrinsics = None
latest_frame_ts = None  # time.time() of the last successful frame grab - see MAX_FRAME_AGE_S
frame_lock = threading.Lock()

# If the depth feed stalls (camera disconnect, pipeline hang, realsense_thread
# stuck/dead) without this, visualization_tick()/autonomous_loop() would keep
# evaluating the obstacle tripwire against the SAME stale frame forever,
# silently driving with no real obstacle protection at all. 1.0s is well
# above the camera's native ~33ms frame interval - a feed that's actually
# alive never gets anywhere close to it.
MAX_FRAME_AGE_S = 1.0

# Held around every wait_for_frames() call on the LEFT pipeline AND
# around get_latest_eye_in_hand_frame()'s stop/restart-with-color dance,
# so the two never touch that pipeline at the same time (an in-flight
# wait_for_frames() call racing a stop()/start() on the same pipeline
# object would raise, or worse, leave it in an inconsistent state).
camera_reconfig_lock = threading.Lock()

def _restore_left_depth_only():
    """Rebuild LEFT's normal (non-color) config - must match
    start_camera()'s own enable_infrared/emitter-disable logic exactly.
    Used by get_latest_eye_in_hand_frame() to restore LEFT after its
    temporary depth+color reconfigure. A second, separately-hardcoded
    depth-only config here (as this used to be) silently and
    permanently drops the mapping feed's IR stream the first time any
    eye-in-hand color capture ever happens, since nothing would ever
    re-enable it afterward."""
    depth_cfg = rs.config()
    depth_cfg.enable_device(left_serial)
    depth_cfg.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
    if _mapping_feed_enabled:
        depth_cfg.enable_stream(rs.stream.infrared, 1, 640, 480, rs.format.y8, 30)
    profile = pipelines[left_serial].start(depth_cfg)
    sensor = profile.get_device().first_depth_sensor()
    depth_scales[left_serial] = sensor.get_depth_scale()
    if _mapping_feed_enabled:
        sensor.set_option(rs.option.emitter_enabled, 0)

if _camera_start_error is None and (_mapping_feed_enabled or (os.getenv("ROVER_GNSS_VO")=="1" and hasattr(gnss_rtk,"state_lock"))):
    try:
        _sensor_worker = localization_producer.start(gnss_rtk,scL,rs, left_serial if _native_rgbd else None)
    except Exception as exc:
        print("Optional localization unavailable:",exc)

def realsense_thread():
    global latest_left, latest_right, latest_frame_ts, latest_metric_ts, latest_left_intrinsics, RUNNING
    while RUNNING:
        try:
            with camera_reconfig_lock:
                fL = pipelines[left_serial].wait_for_frames()
                # Tag the offer under the restart lock so a pre-capture frame
                # cannot be attributed to the post-capture session.
                acquired = time.time()
                dL = fL.get_depth_frame()
                arrL = np.asanyarray(dL.get_data()).copy() if dL else None
                intr = None
                if dL:
                    try:
                        di = dL.profile.as_video_stream_profile().get_intrinsics()
                        intr = (di.fx,di.fy,di.ppx,di.ppy)
                    except Exception:
                        # Normal sector-only mode still works; detour projection
                        # refuses to use a frame without its own intrinsics.
                        pass
                if dL and _sensor_worker and not _scan_hold():
                    try:
                        # Only synchronized while LEFT's own IR stream is
                        # actually enabled (_mapping_feed_enabled) -
                        # get_infrared_frame(1) on a pipeline without that
                        # stream returns an empty/invalid frame, not None,
                        # so gate on the flag rather than on the frame object.
                        irL = fL.get_infrared_frame(1) if _mapping_feed_enabled else None
                        _sensor_worker.offer(dL, irL, acquired)
                    except Exception as exc:
                        print("Mapping offer failed:", exc)

            arrR = None
            if right_serial is not None:
                fR = pipelines[right_serial].wait_for_frames()
                dR = fR.get_depth_frame()
                arrR = np.asanyarray(dR.get_data()) if dR else None

            with frame_lock:
                latest_left = arrL
                latest_left_intrinsics = intr
                latest_right = arrR
                latest_frame_ts = acquired
                latest_metric_ts = time.monotonic()

        except Exception:
            time.sleep(0.01)

if _camera_start_error is None:
    threading.Thread(target=realsense_thread, daemon=True).start()


def _watch_native_clearance():
    # No RTAB-Map computation on the emergency path. The existing hardware
    # watchdog and PL's independent depth-sector veto remain active.
    from mapping.frame_feed import native_clear
    while RUNNING:
        time.sleep(0.03)
        with _serial_lock:
            ticket = _motion.active_native
        if not ticket:
            continue
        try:
            clear = native_clear(ticket, _sensor_worker.feed, localization_producer.runtime())
            if clear and ticket.get("first_map") is True:
                clear = (_timed_drive_is_safe()
                         and _survey_sector_clearance().get("state") == "clear"
                         and not _metric.active)
        except Exception:
            clear = False
        with _serial_lock:
            if not clear and _motion.active_native is ticket:
                _obstacle_tripped_event.set()
                stop("native_depth_or_tracking_lost")


if _native_rgbd:
    threading.Thread(target=_watch_native_clearance, daemon=True).start()

# ================= BATTERY MONITORING =================
# battery_monitor.py's own polling loop, run on its own daemon thread
# with its own asyncio event loop - same architecture as
# realsense_thread()/autonomous_loop() above, just driving an asyncio
# coroutine instead of a plain sync one. Runs inside THIS process (no
# subprocess/systemd unit, no venv path to hardcode - it's the same
# Python environment this file is already running under) and starts
# automatically with no separate command needed.
#
# Imported defensively: if litime_ble isn't installed yet, or anything
# else about this import fails, PL3.7 must keep running regardless -
# the rover's actual movement/camera/mission systems have nothing to do
# with battery telemetry and shouldn't go down because of it.
_battery_stop_event = threading.Event()
_battery_thread_obj = None
# How long on_close() waits for the battery thread's asyncio loop to reach
# session()'s finally (which calls disconnect()) before giving up and
# exiting anyway - generous enough to cover one in-flight BLE connect()
# (up to 10s, see litime_ble's own timeout) plus a disconnect, but bounded
# so a stuck adapter can never hang application shutdown forever.
BATTERY_SHUTDOWN_JOIN_TIMEOUT_S = 15.0
try:
    import battery_monitor
except Exception as e:
    battery_monitor = None
    print(f">> [battery] battery_monitor unavailable, skipping: {e}")


def _battery_thread():
    if battery_monitor is None:
        return
    print(">> [battery] monitoring thread starting")
    try:
        asyncio.run(battery_monitor.main(stop_event=_battery_stop_event))
    except Exception as e:
        # Bluetooth/adapter errors land here too (caught again, on top of
        # battery_monitor.main()'s own internal retry loop) so a truly
        # unexpected failure still can't take this thread's exception into
        # the Tkinter main thread.
        print(f">> [battery] monitoring thread exited: {e}")
    finally:
        print(">> [battery] monitoring thread stopped")


if battery_monitor is not None and (_battery_thread_obj is None or not _battery_thread_obj.is_alive()):
    _battery_thread_obj = threading.Thread(target=_battery_thread, daemon=True)
    _battery_thread_obj.start()

# ================= ARDUINO COMMS-WATCHDOG POLLING =================
# The base Arduino's own comms watchdog (IDGPMotorAccelWithDigger_v2.ino's
# COMMS WATCHDOG section) can stop the motors on its own if this process
# ever stops sending recognized commands - but PL3.7.py otherwise never
# reads anything back from `arduino` (every other use is a bare
# arduino.write()), so without this, nothing here would ever learn that
# happened. Polls get_status periodically; on a trip, logs it once via
# fault_log.py (same place battery/AR4-arm faults go, surfaced through
# Hermes' robot_get_fault_history) and sends clear_watchdog so the same
# trip isn't re-reported on every following poll. Requires v2 firmware -
# see arduino_watchdog.py's header for what happens against v1.
from arduino_watchdog import watchdog_query, watchdog_clear, parse_watchdog_status

ARDUINO_WATCHDOG_POLL_S = 2.0
# New firmware uses the compact W/C protocol. Set to json temporarily when
# running a previously flashed v2 board that does not recognize W/C.
ARDUINO_WATCHDOG_PROTOCOL = os.environ.get("ARDUINO_WATCHDOG_PROTOCOL", "compact").lower()
if ARDUINO_WATCHDOG_PROTOCOL not in ("compact", "json"):
    raise ValueError("ARDUINO_WATCHDOG_PROTOCOL must be compact or json")

_rtk_watchdog_ok_at = 0.0

def _poll_arduino_watchdog():
    global _rtk_watchdog_ok_at
    while RUNNING:
        time.sleep(ARDUINO_WATCHDOG_POLL_S)
        if maintenance_mode:
            continue
        try:
            with _serial_lock:
                if maintenance_mode:
                    continue
                t0 = time.monotonic()
                arduino.reset_input_buffer()
                arduino.write(watchdog_query(ARDUINO_WATCHDOG_PROTOCOL))
                line = arduino.readline().decode(errors="replace").strip()
                latency_s = time.monotonic() - t0
                tripped = parse_watchdog_status(line)
                _log_motion_event("watchdog_poll", latency_s=round(latency_s, 3), got_reply=bool(line), valid_reply=tripped is not None, protocol=ARDUINO_WATCHDOG_PROTOCOL)
                _rtk_watchdog_ok_at = time.monotonic() if tripped is False else 0.0
                if globals().get("_rtk_session") is not None and tripped is not False:
                    stop("rtk_watchdog_invalid")
                if _motion.owner and tripped is not False:
                    stop("phase4_watchdog_invalid")
                if (_local_manual_override and globals().get("_manual_pulse")
                        and _manual_pulse.deadline and tripped is not False):
                    stop("manual_watchdog_invalid")
                if tripped is True:
                    log_fault("arduino_watchdog", "comms watchdog stopped the base Arduino's motors")
                    _log_motion_event("watchdog_tripped")
                    arduino.write(watchdog_clear(ARDUINO_WATCHDOG_PROTOCOL))
        except Exception as e:
            # A serial hiccup here must not take down this thread or
            # anything else - same stance as every other background loop
            # in this file (realsense_thread, the battery thread, etc.).
            _rtk_watchdog_ok_at = 0.0
            if globals().get("_rtk_session") is not None:
                stop("rtk_watchdog_poll_failed")
            if (_local_manual_override and globals().get("_manual_pulse") and _manual_pulse.deadline):
                try:
                    stop("manual_watchdog_poll_failed")
                except Exception:
                    pass
            print(f">> [arduino_watchdog] poll failed: {e}")

threading.Thread(target=_poll_arduino_watchdog, daemon=True).start()

_eye_in_hand_frame_id = 0

def get_latest_eye_in_hand_frame():
    """Returns (color_image_bgr_ndarray, depth_frame, intrinsics,
    frame_id) from this robot's single RealSense camera (mounted at J6).
    Passed into planting_sequence.py's capture_eye_in_hand_frame() so
    that module doesn't need its own camera connection - see the big
    comment above the LEFT pipeline setup for why this reconfigures the
    shared pipeline on demand instead of keeping color on continuously
    or opening a second pipeline.

    This is a real, synchronous camera reconfigure (stop -> start with
    color -> capture -> stop -> restart depth-only), so it takes a
    noticeable moment (auto-exposure needs a few frames to settle) and
    briefly pauses the obstacle-avoidance feed while it runs - acceptable
    since this only happens when AR4 detection deliberately asks for a
    frame, not continuously. frame_id increments on every real call (each
    one is a fresh capture by construction), which is what lets
    capture_eye_in_hand_frame()'s "wait for a new frame" check succeed
    immediately rather than ever actually needing to wait.

    Returns (None, None, None, frame_id) if no color frame came back."""
    global _eye_in_hand_frame_id
    if _camera_start_error is not None or left_serial not in pipelines:
        raise RuntimeError("camera unavailable; restart with camera for autonomous operation")
    with camera_reconfig_lock:
        with _serial_lock:
            if _motion.owner:
                stop("camera_reconfiguration")
                raise RuntimeError("navigation interrupted, retry capture when stationary")
            _motion.invalidate()
            if _sensor_worker:
                _sensor_worker.invalidate()
        pipelines[left_serial].stop()
        try:
            cfg = rs.config()
            cfg.enable_device(left_serial)
            cfg.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
            cfg.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
            pipelines[left_serial].start(cfg)
            try:
                frames = None
                for _ in range(5):  # let auto-exposure settle
                    frames = pipelines[left_serial].wait_for_frames()
                aligned = align_left.process(frames)
                color_frame = aligned.get_color_frame()
                depth_frame = aligned.get_depth_frame()
                _eye_in_hand_frame_id += 1
                if not color_frame:
                    return None, None, None, _eye_in_hand_frame_id
                color_image = np.asanyarray(color_frame.get_data())
                intrinsics = color_frame.profile.as_video_stream_profile().intrinsics
                return color_image, depth_frame, intrinsics, _eye_in_hand_frame_id
            finally:
                pipelines[left_serial].stop()
        finally:
            _restore_left_depth_only()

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
    # Local UI confirmation, never an API motion-enable switch.
    from tkinter import messagebox
    if MODE == "AUTO":
        _local_manual_command("S")
        mode_label.config(text=f"Mode: {MODE}")
        return
    try:
        p = _mission.progress()
        if p["mission_status"] not in ("not_started","paused","running"):
            raise ValueError("Load an intended nonempty mission first")
        rows = []
        for t in p["tasks_spec"][p["current_index"]:]:
            if t["type"] != "goto":
                break
            rows.append(f"{t.get('id', 'waypoint')}: {t['lat']:.8f}, {t['lon']:.8f} (radius {t['radius_m']} m)")
        # Showing the exact route permits an informed local review; no
        # permission is generated by a language model or by a bridge caller.
        if not rows:
            raise ValueError("Current mission task is not a GPS waypoint")
        if not messagebox.askyesno("RTK mission — local authorization",
                "Review this route and physically secure the arm/camera. Keep the test area clear, "
                "verify the emergency stop and remain at the controls.\n\n"
                + "\n".join(rows[:20]) + ("\n..." if len(rows)>20 else "")):
            return
        if len(rows)>20:
            raise ValueError("Review at most 20 contiguous GPS waypoints")
        _rtk_start_local(p)
    except Exception as exc:
        messagebox.showerror("RTK mission not started", str(exc))
    mode_label.config(text=f"Mode: {MODE}")

tk.Button(root, text="Toggle AUTO / MANUAL", width=25, command=toggle_mode).pack(pady=5)

def authorize_agent_mission():
    from tkinter import messagebox
    try:
        p=_mission.progress()
        if p["mission_status"] not in ("not_started","paused") or p["current_index"] is None:
            raise ValueError("Save a nonempty GPS mission or pause it first")
        rows=[]
        for t in p["tasks_spec"][p["current_index"]:]:
            if t["type"]!="goto":
                raise ValueError("Agent authorization is for GPS-only missions")
            rows.append(f"{t['id']}: {t['lat']:.8f}, {t['lon']:.8f} (radius {t['radius_m']} m)")
        if not 1<=len(rows)<=20:
            raise ValueError("Review 1..20 GPS waypoints")
        action="START" if p["mission_status"]=="not_started" else "RESUME"
        if messagebox.askyesno("Authorize agent "+action,
                "Grant a single "+action+" of this exact route for up to five minutes. "
                "Stay at the controls; verify the emergency stop, secured arm and clear test area. "
                "This grants permission only; the controller checks all interlocks again at activation.\n\n"
                +"\n".join(rows)):
            _rtk_grant_local(p)
            messagebox.showinfo("Agent mission","One-use permission issued. Agent may now request "+action+".")
    except Exception as exc:
        messagebox.showerror("Agent mission not authorized",str(exc))

tk.Button(root,text="Authorize agent START / RESUME",width=29,command=authorize_agent_mission).pack(pady=5)

# Precision toggle
precision_state = {"on": False}
def toggle_precision():
    if _local_manual_override:
        _local_precision_toggle()
        return
    if globals().get("_rtk_session") is not None:
        stop("rtk_precision_change")
        return
    precision_state["on"] = not precision_state["on"]
    send("P")  # Arduino toggles internally
    prec_btn.config(text=f"Precision: {'ON' if precision_state['on'] else 'OFF'}")

prec_btn = tk.Button(root, text="Precision: OFF", width=25, command=toggle_precision)
prec_btn.pack(pady=5)

home_btn = tk.Button(root, text="Home AR4", width=25, command=start_ar4_homing)
home_btn.pack(pady=5)

dig_btn = tk.Button(root, text="Run AR4 Dig Sequence", width=25, command=start_dig_sequence)
dig_btn.pack(pady=5)

seedling_btn = tk.Button(root, text="Run AR4 Seedling Program", width=25, command=start_ar4_seedling_program)
seedling_btn.pack(pady=5)

seedling_hardcoded_btn = tk.Button(root, text="Run AR4 Seedling Program (hardcoded)", width=25, command=start_ar4_seedling_program_hardcoded)
seedling_hardcoded_btn.pack(pady=5)

frame = tk.Frame(root)
frame.pack(pady=10)

tk.Button(frame, text="Forward", width=10, command=lambda: _local_manual_command("F")).grid(row=0, column=1)
tk.Button(frame, text="Left",    width=10, command=lambda: _local_manual_command("L")).grid(row=1, column=0)
tk.Button(frame, text="STOP BASE", width=10, command=lambda: _local_manual_command("S")).grid(row=1, column=1)
tk.Button(frame, text="Right",   width=10, command=lambda: _local_manual_command("R")).grid(row=1, column=2)
tk.Button(frame, text="Back",    width=10, command=lambda: _local_manual_command("B")).grid(row=2, column=1)
tk.Button(frame, text="Up",      width=10, command=lambda: _local_aux_command("U")).grid(row=3, column=0)
tk.Button(frame, text="Down",    width=10, command=lambda: _local_aux_command("D")).grid(row=3, column=1)
tk.Button(frame, text="Stop",    width=10, command=lambda: _local_manual_command("S")).grid(row=3, column=2)
for _col, _speed in enumerate(("1", "2", "3")):
    tk.Button(frame, text=_speed, width=10, command=lambda c=_speed: _local_aux_command(c)).grid(row=4, column=_col)
manual_status = tk.Label(root, text="Local STOP / direction keys have priority")
manual_status.pack()
tk.Button(root, text="DIRECT MANUAL RECOVERY (no camera veto)", command=lambda: _local_select_direct(True)).pack(pady=3)
tk.Button(root, text="Assisted manual (camera protection)", command=lambda: _local_select_direct(False)).pack(pady=3)
tk.Button(root, text="Release manual override (stopped)", command=lambda: _local_release_manual()).pack(pady=5)

def key(event):
    if event.char == 'p':
        toggle_precision()
        return
    command = {"w":"F","s":"B","a":"L","d":"R","x":"S"}.get(event.char.lower())
    if command is not None:
        _local_manual_command(command)
    elif event.keysym == "Escape":
        _local_manual_command("S")

root.bind("<Key>", key)

# ================= LOCAL CONTROL BRIDGE (for Hermes plugin tools) =================
# Loopback-only HTTP server so a local process (the Hermes rover_control
# plugin's tool handlers) can drive this robot WITHOUT opening a second
# connection to the base Arduino - this file already holds that serial port
# open for the whole program's life. This is the one process that owns the
# RealSense, GPS (stubbed), base Arduino, and per-call Teensy/Nano
# connections; the Tkinter mainloop and this HTTP server run independently
# (server on a daemon thread) so a slow/blocked request can't freeze manual
# steering, and vice versa. GET /health and POST /command both dispatch
# through _handle_control_command(), which stays plain dict-in/dict-out and
# doesn't know or care that its transport is HTTP rather than a raw socket -
# internally still maps to the existing send()/stop()/toggle_precision()
# calls since the Arduino hasn't been reflashed to the v2 JSON firmware yet;
# once it has, this can forward to a platform_client.PlatformRobot instance
# instead of translating by hand. 127.0.0.1 only - never reachable off this
# machine.
#
# Every motion request here is a bounded pulse (stopped by a Timer), never
# "drive until told otherwise" - the same non-negotiable the Hermes tool
# design settled on: no tool call starts unbounded motion with no re-check.

import json
import shutil
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

CONTROL_HOST = "127.0.0.1"
CONTROL_PORT = 8765
BRIDGE_MAX_PULSE_S = 5.0

# Motion-pulse log for battery_monitor.py's mechanical-resistance
# correlation (see that file's _check_pulse_correlation) - every bounded
# drive/third_motor pulse gets one record with its exact start/end time,
# written the instant the pulse is DISPATCHED (not when it completes;
# duration is already known and bounded, so there's no need to wait).
MOTION_LOG_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "motion_log.jsonl")

def _log_motion_pulse(pulse_type, direction, duration):
    try:
        now = time.time()
        with open(MOTION_LOG_FILE, "a") as f:
            f.write(json.dumps({
                "ts_start": now, "ts_end": now + duration,
                "type": pulse_type, "direction": direction, "duration_s": duration,
            }) + "\n")
    except Exception:
        pass  # logging must never block/break the actual motion command

# Command-lifecycle diagnostic log - separate file from MOTION_LOG_FILE
# (which battery_monitor.py's pulse correlation parses with a specific
# schema - ts_start/ts_end/type/direction/duration_s per SCHEDULED pulse,
# not touched here) since this instead records what ACTUALLY happened and
# why: every real direction/stop command sent to the Arduino, with a
# reason for every stop, plus the watchdog poll's own measured serial
# round-trip latency - the evidence needed to tell a missed renewal, an
# obstacle trip, a watchdog trip, or an Arduino-side stepping stall apart
# after the fact, instead of guessing.
MOTION_EVENTS_LOG_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "motion_events.jsonl")

def _log_motion_event(event, **fields):
    try:
        record = {"ts": time.time(), "event": event}
        record.update(fields)
        with open(MOTION_EVENTS_LOG_FILE, "a") as f:
            f.write(json.dumps(record) + "\n")
    except Exception:
        pass  # logging must never block/break the actual motion command

def _manual_clearance():
    # Keep existing geometry/depth veto. This is not rear/side swept-volume
    # certification; local operator must have direct sight of the platform.
    try:
        result = _dispatch_control_command({"cmd":"check_clearance"})
        return result.get("state") == "clear" and result.get("fresh") is True
    except Exception:
        return False

def _manual_stop_outputs():
    """Attempt both independent BASE Arduino stop commands, even if one fails."""
    global last_cmd, _rtk_stop_failed
    failed=[]
    for data in (b"S\n",b"X\n"):
        try:
            if maintenance_mode or arduino.write(data)!=len(data):
                raise OSError("stop write unavailable or short")
        except Exception as exc:
            failed.append(str(exc))
    if failed:
        _rtk_stop_failed=True
        raise OSError("; ".join(failed))
    last_cmd="S"

def _direct_recovery_active():
    return _local_manual_override and _local_direct_recovery and MODE=="MANUAL"

def _manual_block_reason():
    if not RUNNING or not _local_manual_override or MODE!="MANUAL":
        return "local controller unavailable"
    if maintenance_mode:
        return "Arduino serial owned by firmware maintenance"
    if _rtk_stop_failed:
        return "previous hardware stop/write unconfirmed"
    # A scan hold is an autonomy/admission restriction, not permission
    # for a human to steer. Keep the marker intact for autonomous paths.
    if _metric.active:
        return "waiting for previous physical controller to settle"
    if not 0 < _rtk_watchdog_ok_at or not 0 <= time.monotonic()-_rtk_watchdog_ok_at <= 3.5:
        return "Arduino watchdog not confirmed healthy"
    if _direct_recovery_active():
        # No camera/localization/mission dependency. Firmware P is a
        # legacy toggle: the flag is NOT measured speed. Local physical
        # commissioning must confirm the actual slow setting before use.
        if not precision_state["on"]:
            return "select low-speed Precision locally before recovery"
    elif not _manual_clearance():
        return "assisted manual: blocked or stale depth"
    return None

class ManualJogBlocked(RuntimeError):
    """A local pre-write guard, distinct from an uncertain hardware write."""

def _manual_write(code):
    global last_cmd, _rtk_stop_failed
    reason=_manual_block_reason()
    if code not in ("F","B","L","R") or reason or (
            not _direct_recovery_active() and _obstacle_tripped_event.is_set()):
        raise ManualJogBlocked(reason or "manual jog interlock")
    data=(code+"\n").encode()
    if arduino.write(data)!=len(data):
        _rtk_stop_failed=True
        raise OSError("local jog write unconfirmed")
    last_cmd=code
    _log_motion_event("send",cmd=code,owner="local_direct" if _direct_recovery_active() else "local_manual")

def _local_precision_toggle():
    """Local UI only while override owns base; never called by bridge in override."""
    global _rtk_stop_failed
    with _serial_lock:
        if (not _local_manual_override or last_cmd!="S" or _manual_pulse.deadline
                or maintenance_mode or _rtk_stop_failed or _metric.active
                or not 0 < _rtk_watchdog_ok_at or not 0 <= time.monotonic()-_rtk_watchdog_ok_at <= 3.5):
            manual_status.config(text="Stop and resolve hardware interlock before changing precision")
            return False
        try:
            if arduino.write(b"P\n")!=2:
                raise OSError("precision command unconfirmed")
            precision_state["on"]=not precision_state["on"]
            prec_btn.config(text=f"Precision: {'ON' if precision_state['on'] else 'OFF'}")
            manual_status.config(text="Precision command sent; verify actual slow speed")
            return True
        except Exception as exc:
            _rtk_stop_failed=True
            _log_motion_event("local_precision_failed",error=str(exc))
            return False

def _local_select_direct(enabled):
    """Explicit local-only recovery selection, stopped first in either direction."""
    global _local_direct_recovery
    with _serial_lock:
        if not _local_manual_command("S") or _rtk_stop_failed:
            return False
        _local_direct_recovery=bool(enabled)
        manual_status.config(text=("DIRECT RECOVERY — camera warnings only; verify slow speed and line of sight"
                                   if enabled else "Assisted manual — depth checks active"))
        _log_motion_event("local_recovery_selection",direct=_local_direct_recovery)
        return True

def _depth_trip(reason):
    # Keep the obstacle indication even in direct local recovery. Never
    # suppress the automatic trip for an agent or assisted local mode.
    with _serial_lock:
        _obstacle_tripped_event.set()
        if _direct_recovery_active():
            return
        _cancel_active_timed_drive()
        _drive_pulse.cancel()
        stop(reason=reason)

def _local_manual_command(code):
    """Only local Tk callbacks; no bridge permission/AI involved."""
    global _local_manual_override, MODE, last_cmd, _rtk_stop_failed
    with _serial_lock:
        new_owner=not _local_manual_override
        takeover=(new_owner and (
            MODE!="MANUAL" or _rtk_session is not None or _motion.owner
            or _metric.active or _drive_pulse.deadline>0 or last_cmd!="S"
            or (_active_timed_drive and _active_timed_drive.is_alive())))
        _local_manual_override=True
        MODE="MANUAL"
        _rtk_revoke_grant()
        _cancel_active_timed_drive()
        _drive_pulse.cancel()
        _manual_pulse.cancel()
        _motion.invalidate()
        # Exit autonomous mode before any other command can move the base.
        if _rtk_session is not None:
            try:
                _rtk_finish("local_manual_takeover",pause=True)
            except Exception as exc:
                # _rtk_zero independently latches actual serial failures.
                _log_motion_event("local_takeover_checkpoint_failed",error=str(exc))
            takeover=True
        if _metric.active:
            _metric.cancel()
        running_mission=False
        if new_owner or takeover or code=="S":
            try:
                running_mission=_mission.progress()["mission_status"]=="running"
            except Exception:
                # Already latched local ownership; mission storage failure
                # must not prevent a human from stopping or later jogging.
                running_mission=True
            if running_mission:
                takeover=True
        if takeover or code=="S" or last_cmd not in ("S",code):
            if maintenance_mode:
                _rtk_stop_failed=True
                manual_status.config(text="Manual hold; serial unavailable — isolate motion power")
                return False
            try:
                # Always transmit both stops, even if last_cmd already S.
                _manual_stop_outputs()
            except Exception as exc:
                _rtk_stop_failed=True
                manual_status.config(text="STOP unconfirmed — isolate motion power")
                _log_motion_event("local_stop_failed",error=str(exc))
                return False
            if running_mission:
                try:
                    result=_mission.pause("local_manual_takeover")
                    if "error" in result:
                        raise RuntimeError(result["error"])
                except Exception as exc:
                    manual_status.config(text="Stop sent; mission pause unconfirmed")
                    _log_motion_event("local_pause_failed",error=str(exc))
                    return code=="S" and not _rtk_stop_failed
            manual_status.config(text=("Manual hold — resolve stop fault before jogging" if _rtk_stop_failed
                                       else "Manual override — stop sent; press direction to jog"))
            _log_motion_event("local_manual_takeover",reason="local_button",command=code)
            return code=="S"
        # Do not automatically reverse direction on the same input.
        if code not in ("F","B","L","R"):
            manual_status.config(text="Auxiliary controls require separate safe local operation")
            return False
        reason=_manual_block_reason()
        if reason:
            # Renewals must not cancel their timer and leave an earlier jog running.
            try:
                stop("local_manual_jog_blocked")
            except Exception:
                manual_status.config(text="STOP unconfirmed — isolate motion power")
                return False
            manual_status.config(text="Manual jog blocked: "+reason)
            return False
        # In direct recovery retain the obstacle alarm as telemetry, never
        # clear it to make autonomy appear safe.
        if not _direct_recovery_active():
            _obstacle_tripped_event.clear()
        try:
            _manual_pulse.renew(code,.20 if _direct_recovery_active() else .35)
            manual_status.config(text=("DIRECT RECOVERY — bounded jog, camera warnings only"
                                       if _direct_recovery_active() else "Assisted manual — bounded jog"))
            return True
        except ManualJogBlocked as exc:
            _manual_pulse.cancel()
            try:
                _manual_stop_outputs()
            except Exception:
                manual_status.config(text="STOP unconfirmed — isolate motion power")
                return False
            manual_status.config(text="Manual jog blocked: "+str(exc))
            return False
        except Exception as exc:
            _rtk_stop_failed=True
            _manual_pulse.cancel()
            try:
                _manual_stop_outputs()
            except Exception:
                pass
            manual_status.config(text="Jog unconfirmed — isolate motion power")
            _log_motion_event("local_jog_failed",error=str(exc))
            return False

def _local_aux_command(code):
    with _serial_lock:
        if (MODE!="MANUAL" or _local_manual_override or _rtk_session is not None or _motion.owner
                or _metric.active or _first_map_live or _native_rgbd
                or os.getenv("ROVER_PHASE4_LIVE")=="1"
                or os.getenv("ROVER_RTK_MISSION_LIVE")=="1"):
            _local_manual_command("S")
            manual_status.config(text="Auxiliary isolated; local base override active")
            return False
        send(code)
        return True

def _local_release_manual():
    global _local_manual_override, _local_direct_recovery
    with _serial_lock:
        if _camera_start_error is not None:
            manual_status.config(text="Camera startup unavailable — local control only until restart")
            return False
        try:
            mission_running = _mission.progress()["mission_status"]=="running"
        except Exception:
            manual_status.config(text="Mission checkpoint unavailable; stay in local control")
            return False
        if (not _local_manual_override or last_cmd!="S" or _manual_pulse.deadline
                or _rtk_stop_failed or maintenance_mode or _metric.active or _scan_hold()
                or (_active_timed_drive and _active_timed_drive.is_alive())
                or mission_running):
            manual_status.config(text="Stop platform and resolve hardware faults before release")
            return False
        _local_manual_override=False
        _local_direct_recovery=False
        _rtk_revoke_grant()
        _motion.invalidate()
        manual_status.config(text="Manual override released; fresh authorization required")
        return True

# Renewable (not accumulating) drive-pulse deadline - see drive_pulse.py
# for why this logic lives in its own module and the full reasoning.
from drive_pulse import DrivePulse
_drive_pulse = DrivePulse(send, lambda: stop(reason="drive_pulse_expired"), BRIDGE_MAX_PULSE_S, lock=_serial_lock)
_manual_pulse = DrivePulse(_manual_write, lambda: stop("local_manual_jog_expired"), .35, lock=_serial_lock)

# ---- platform_drive_timed: one deterministic local controller for one
# continuous drive request up to TIMED_DRIVE_MAX_S, independent of how
# fast the caller (Hermes agent) can issue renewal calls of its own - see
# timed_drive.py for the full reasoning. Reuses _drive_pulse/stop() as its
# underlying bounded pulse/stop action, so every existing safety net
# (obstacle debounce, Arduino comms watchdog, send()'s de-dup) still
# applies unchanged; this only adds the renewal scheduling on top.
from timed_drive import TimedDrive

TIMED_DRIVE_MAX_S = 18.0
TIMED_DRIVE_RENEW_INTERVAL_S = 2.0  # well under BRIDGE_MAX_PULSE_S - renews with margin to spare

_timed_drive_lock = threading.Lock()
_active_timed_drive = None

def _cancel_active_timed_drive():
    """Ends whatever TimedDrive is currently running, if any - called by
    every path that must immediately terminate movement (explicit stop,
    obstacle trip, maintenance mode, mode toggle) so a still-renewing
    timed drive can't undo that stop on its own next cycle."""
    with _timed_drive_lock:
        if _active_timed_drive is not None:
            _active_timed_drive.cancel()

def _timed_drive_is_safe():
    return RUNNING and not _local_manual_override and not globals().get("_rtk_stop_failed", False) and not _scan_hold() and not maintenance_mode and MODE == "MANUAL" and not _obstacle_tripped_event.is_set()

# Cross-process signal to battery_monitor.py (a separate OS process - see
# that file's header for why it isn't imported here) that a mission has
# just started running, so it resets its mission_wh_consumed counter.
# Same loosely-coupled marker-file pattern mission.json/progress.json
# already use.
MISSION_ENERGY_RESET_MARKER = os.path.join(os.path.dirname(os.path.abspath(__file__)), "mission_energy_reset_request.json")
SEEDLING_PLANTED_MARKER = os.path.join(os.path.dirname(os.path.abspath(__file__)), "seedling_planted_request.json")

# capture_image/get_depth: lets an agent (via the rover_control Hermes
# plugin) pull a color+depth frame pair from the shared eye-in-hand
# RealSense, hand the color image off to an external vision tool
# ("Moonlight", per the user - not implemented here, this just produces
# the image), then ask for the real-world depth at whatever pixel that
# external tool points back at. Reuses get_latest_eye_in_hand_frame() -
# same camera-reconfigure dance every other eye-in-hand caller in this
# file already goes through, nothing new opened.
CAPTURES_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "captures")
os.makedirs(CAPTURES_DIR, exist_ok=True)

# Recent captures, keyed by capture_id, so capture_image + get_depth are
# an explicitly PAIRED call (get_depth must be given the capture_id it
# belongs to) instead of implicitly "whatever was captured most
# recently" - a second capture no longer silently invalidates an
# in-flight depth lookup for the first one. Each entry holds the
# pyrealsense2 depth_frame + intrinsics in memory (not JSON-serializable,
# mirrors how grasp_point_from_detection() already consumes a live
# depth_frame directly) plus the two file paths, so evicting an entry
# can delete its files in the same place - one cleanup policy, not two.
_captures = {}  # capture_id -> {"depth_frame", "intrinsics", "frame_id", "ts", "color_path", "depth_path"}
CAPTURE_TTL_S = 300     # how long a capture stays queryable
MAX_CAPTURES = 10       # hard cap regardless of age

# log_event: promotes a significant moment (a completed/failed task step,
# optionally with a capture_image result as evidence) into a PERMANENT,
# append-only record - separate from _captures' eviction policy above on
# purpose. _captures is a short-lived working cache for depth lookups;
# this is meant to accumulate indefinitely as a history for reviewing
# what the agent did, and later as raw material for agent development
# (training/eval data, debugging a bad run) - nothing here ever deletes
# from HISTORY_DIR/HISTORY_LOG automatically.
HISTORY_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "history")
os.makedirs(HISTORY_DIR, exist_ok=True)
HISTORY_LOG = os.path.join(HISTORY_DIR, "events.jsonl")

def _log_event(task, outcome, notes, capture_id):
    ts_ms = int(time.time() * 1000)
    event_id = f"evt_{ts_ms}"

    record = {
        "id": event_id,
        "ts": time.time(),
        "task": task,
        "outcome": outcome,
        "notes": notes,
        "capture_id": capture_id,
        "color_image_path": None,
        "depth_image_path": None,
        "images_available": False,
    }

    # If capture_id points at a still-live capture, COPY its files into
    # permanent storage (the original captures/ copy is still subject to
    # _evict_old_captures() and will eventually be deleted out from under
    # a reference that only kept the old path). An expired/unknown
    # capture_id still logs the event, just without images - the event
    # itself (what happened, when, outcome) is the part that must never
    # be lost even if the evidence already aged out.
    if capture_id:
        entry = _captures.get(capture_id)
        if entry:
            try:
                color_dst = os.path.join(HISTORY_DIR, f"{event_id}_color.jpg")
                depth_dst = os.path.join(HISTORY_DIR, f"{event_id}_depth.png")
                shutil.copy2(entry["color_path"], color_dst)
                shutil.copy2(entry["depth_path"], depth_dst)
                record["color_image_path"] = color_dst
                record["depth_image_path"] = depth_dst
                record["images_available"] = True
            except OSError as e:
                record["notes"] = f"{notes or ''} [image copy failed: {e}]".strip()
        else:
            record["notes"] = f"{notes or ''} [capture_id {capture_id!r} unknown/expired - no images archived]".strip()

    with open(HISTORY_LOG, "a") as f:
        f.write(json.dumps(record) + "\n")

    # Heuristic, not a real mission-schema field: mission.json's tasks are
    # only "goto"/"action" today, with nothing marking "this one plants a
    # seedling" - rather than guess that every completed "action" task is
    # a seedling (wrong for e.g. a homing/calibration action), this only
    # fires when the task string itself says "seedling" (case-insensitive) -
    # true for a mission.json task id like "seedling_3", and equally true
    # for a direct robot_log_event(task="seedling_planted", ...) call.
    # Tells battery_monitor.py (separate OS process) to log this seedling's
    # Wh cost since the previous one - see SEEDLING_PLANTED_MARKER's comment.
    if outcome == "success" and task and "seedling" in task.lower():
        try:
            with open(SEEDLING_PLANTED_MARKER, "w") as f:
                json.dump({"ts": time.time(), "task_id": task}, f)
        except Exception:
            pass

    return record

# mission tracking: see mission_tracker.py's own header for why this is
# deliberately separate from (and simpler than) gnss_rtk.py's old
# waypoint_index/save_progress() - this is agent-driven, not
# distance-triggered, so it works the same whether or not GPS is live.
_mission = MissionTracker()

_OUTCOME_TO_LOG = {"done": "success", "failed": "failure", "skipped": "info"}

def _evict_old_captures():
    now = time.time()
    expired = [cid for cid, c in _captures.items() if now - c["ts"] > CAPTURE_TTL_S]
    survivors = [cid for cid in _captures if cid not in expired]
    if len(survivors) > MAX_CAPTURES:
        survivors.sort(key=lambda cid: _captures[cid]["ts"])
        expired += survivors[:len(survivors) - MAX_CAPTURES]
    for cid in expired:
        entry = _captures.pop(cid, None)
        if not entry:
            continue
        for path in (entry.get("color_path"), entry.get("depth_path"), entry.get("raw_path")):
            if path and os.path.exists(path):
                try:
                    os.remove(path)
                except OSError:
                    pass

def _handle_control_command(doc):
    # Lifecycle updates must not race an arrival checkpoint or local review.
    if str(doc.get("cmd","")).startswith("mission_") or doc.get("cmd") in ("rtk_mission_status","rtk_detour_assist","get_status",
            "phase4_step","drive","drive_timed","third_motor","set_third_speed","set_precision",
            "stop","stop_all","metric_calibrate","metric_move","enter_maintenance","exit_maintenance"):
        with _serial_lock:
            return _dispatch_control_command(doc)
    return _dispatch_control_command(doc)

def _dispatch_control_command(doc):
    global _active_timed_drive
    cmd = doc.get("cmd")

    if _local_manual_override and cmd in (
            "phase4_step","drive","drive_timed","third_motor","set_third_speed","set_precision",
            "metric_calibrate","metric_move","metric_rotate","enter_maintenance","mission_start",
            "mission_resume","mission_start_current_task","mission_complete_task","rtk_detour_assist"):
        return {"msg":"error","data":"LOCAL_MANUAL_OVERRIDE_ACTIVE"}
    
    if cmd == "hello":
        return {"msg": "hello", "board": "PL3.7_bridge"}

    if cmd == "get_gps":
        try:
            fix = _rtk_fix()
        except Exception as exc:
            return {"msg":"error","data":str(exc)}
        now = time.time()
        return {"msg":"gps","mock":False,"verified":False,**fix,
                "fix_age_s":now-fix["fix_ts"],"heading_age_s":now-fix["heading_ts"]}

    if cmd == "rtk_mission_status":
        with _serial_lock:
            return {"msg":"rtk_mission_status","navigation":_rtk_status(),
                    "mission":_mission.progress()}

    if cmd == "rtk_detour_assist":
        return _rtk_agent_assist(doc)

    if globals().get("_rtk_stop_failed", False) and cmd not in (
            "hello","get_status","check_clearance","mission_get_progress","stop","stop_all","mission_pause","mission_cancel"):
        return {"msg":"error","data":"RTK stop unconfirmed; isolate motion power and inspect before restarting"}
    if globals().get("_rtk_session") is not None and cmd not in (
            "get_status","check_clearance","mission_get_progress","hello",
            "stop","stop_all","mission_pause","mission_cancel"):
        return {"msg":"error","data":"RTK owns the platform; pause or stop before other actions"}

    if cmd == "phase4_step":
        if os.getenv("ROVER_RTK_MISSION_LIVE")=="1":
            return {"msg":"error","data":"dedicated RTK controller selected"}
        clearance = (_survey_sector_clearance() if _first_map_live
                     else _handle_control_command({"cmd":"check_clearance"}))
        from mapping.frame_feed import native_clear
        with _serial_lock:
            return _motion.step(doc.get("ticket"), lambda: (
                _timed_drive_is_safe() and clearance.get("state")=="clear"
                and latest_frame_ts and 0<=time.time()-latest_frame_ts<=MAX_FRAME_AGE_S
                and not (_active_timed_drive and _active_timed_drive.is_alive())
                and not _drive_pulse.deadline>time.monotonic()
                and not _metric.active
                and (_motion.owner or last_cmd=="S")),
                native_guard=(lambda ticket: _sensor_worker is not None and
                    native_clear(ticket, _sensor_worker.feed, localization_producer.runtime()))
                    if _native_rgbd else None)

    if cmd == "get_safe_distance":
        return _metric_snapshot()
    if cmd in ("metric_status", "metric_verify", "metric_position"):
        return _metric.status()
    if cmd == "metric_rotate":
        return {"msg":"error","data":"rotation disabled until swept-volume sensing and angular odometry are installed"}
    if cmd in ("metric_calibrate", "metric_move"):
        if _first_map_live or os.getenv("ROVER_RTK_MISSION_LIVE")=="1":
            return {"msg": "error", "data": "first-map mode blocks metric commands"}
        with _serial_lock:
            if _active_timed_drive is not None and _active_timed_drive.is_alive():
                return {"msg":"error","data":"timed drive active"}
            if last_cmd not in (None, "S"):
                return {"msg":"error","data":"stop platform first"}
            return _metric.start("calibrate" if cmd=="metric_calibrate" else "move", doc)
    if _metric.active and cmd in ("drive","drive_timed","third_motor","set_third_speed","set_precision","capture_image","enter_maintenance","exit_maintenance"):
        return {"msg":"error","data":"metric job active; stop first"}
    if cmd == "get_status":
        try:
            gnss_status = _rtk_fix()
            now = time.time()
            gnss_status.update(fix_age_s=now-gnss_status["fix_ts"],
                               heading_age_s=now-gnss_status["heading_ts"],
                               verified=False)
        except Exception as exc:
            gnss_status = {"verified":False,"reason":str(exc)}
        return {
            "msg": "status",
            **_scan_status(),
            "motion_epoch": _motion.epoch,
            "phase4_live": os.getenv("ROVER_PHASE4_LIVE")=="1",
            "first_map_live": _first_map_live,
            "native_rgbd": _native_rgbd,
            "obstacle_tripped": _obstacle_tripped_event.is_set(),
            "mode": MODE,
            "local_manual_override": _local_manual_override,
            "local_direct_recovery": _direct_recovery_active(),
            "camera_start_error": _camera_start_error,
            "rtk_mission": _rtk_status(),
            "precision": precision_state["on"],
            "last_cmd": last_cmd,
            "gps_pos_ok": gnss_rtk.lat is not None and gnss_rtk.lon is not None,
            "gnss": gnss_status,
            "maintenance_mode": maintenance_mode,
            "metric_active": _metric.active,
            # Obstacle distances (left_dist/center_dist/right_dist) live only
            # inside autonomous_loop()'s local scope today - not published to
            # a shared variable, so they're not available here yet.
        }

    if cmd == "check_clearance":
        # Reuse the live depth pipeline, not an RGB capture or a new camera.
        from platform_clearance import describe_clearance
        with frame_lock:
            left = None if latest_left is None else latest_left.copy()
            right = None if latest_right is None else latest_right.copy()
            timestamp = latest_frame_ts
        threshold = doc.get("clearance_m", BASE_SAFE_DISTANCE)
        if isinstance(threshold, bool) or not isinstance(threshold, (int, float)) or not STOP_DISTANCE <= threshold <= 6:
            return {"msg": "error", "data": "clearance_m outside supported bounds"}
        return dict(describe_clearance(left, right, depth_scales.get(left_serial),
                                  depth_scales.get(right_serial), frame_ts=timestamp,
                                  now=time.time(), max_age_s=MAX_FRAME_AGE_S,
                                  expect_right=right_serial is not None, band_half=BAND_BASE,
                                  clearance_m=threshold), frame_timestamp=timestamp)

    if cmd in ("drive", "drive_timed", "third_motor", "set_third_speed", "set_precision", "enter_maintenance") and _scan_hold():
        return {"msg": "error", "data": "arm scan hold active"}

    if cmd == "enter_maintenance":
        return enter_maintenance()

    if cmd == "exit_maintenance":
        return exit_maintenance()

    # Hard block, not best-effort: the whole point of maintenance mode is
    # that robot_firmware's firmware_upload/firmware_verify can rely on
    # movement being IMPOSSIBLE while it owns the USB port, not just
    # unlikely. `arduino` is closed during maintenance - any of these would
    # throw on arduino.write() anyway, but this returns a clear reason
    # instead of a raw "I/O operation on closed file" traceback.
    if maintenance_mode and cmd in ("drive", "drive_timed", "stop", "stop_all", "third_motor", "set_precision"):
        return {"msg": "error", "data": "platform is in maintenance mode (firmware upload in progress) - call exit_maintenance first"}

    if _native_rgbd and cmd in ("drive", "drive_timed"):
        return {"msg":"error","data":"native mapping requires reviewed Phase 4 motion"}
    if cmd == "drive":
        direction = doc.get("dir")
        code = {"forward": "F", "back": "B", "left": "L", "right": "R"}.get(direction)
        if code is None:
            return {"msg": "error", "data": "bad direction"}
        requested_duration = float(doc.get("duration", 1.0))
        _cancel_active_timed_drive()
        _obstacle_tripped_event.clear()
        duration = _drive_pulse.renew(code, requested_duration)
        _log_motion_pulse("drive", direction, duration)
        return {"msg": "ack", "duration_s": duration}

    if cmd == "drive_timed":
        # One request, one deterministic local controller, instead of the
        # caller chaining several platform_drive calls and adding up their
        # (possibly overlapping) durations itself - see timed_drive.py.
        direction = doc.get("dir")
        code = {"forward": "F", "back": "B", "left": "L", "right": "R"}.get(direction)
        if code is None:
            return {"msg": "error", "data": "bad direction"}
        requested_duration = float(doc.get("duration_s", doc.get("duration", 1.0)))
        duration = max(0.1, min(requested_duration, TIMED_DRIVE_MAX_S))

        with _timed_drive_lock:
            if _active_timed_drive is not None:
                _active_timed_drive.cancel()
            _obstacle_tripped_event.clear()

            def _stop_with_reason():
                with _serial_lock:
                    if not _local_manual_override and _active_timed_drive is controller:
                        stop(reason=f"timed_drive_{controller.stop_reason}")

            controller = TimedDrive(
                _drive_pulse.renew, _stop_with_reason, _timed_drive_is_safe,
                pulse_s=BRIDGE_MAX_PULSE_S, renew_interval_s=TIMED_DRIVE_RENEW_INTERVAL_S,
            )
            _active_timed_drive = controller

        _log_motion_pulse("drive_timed", direction, duration)
        _log_motion_event("drive_timed_start", direction=direction, requested_duration_s=duration)
        controller.start(code, duration)
        return {"msg": "ack", "duration_s": duration}

    if cmd in ("stop", "stop_all"):
        _cancel_active_timed_drive()
        _drive_pulse.cancel()
        stop(reason="explicit_stop_command")
        # Acknowledging a previous trip never resumes a run. Only a new
        # epoch and an independently reviewed task may start again.
        if (os.getenv("ROVER_PHASE4_LIVE")=="1" or _first_map_live) and _obstacle_tripped_event.is_set():
            check = _survey_sector_clearance() if _first_map_live else _handle_control_command({"cmd":"check_clearance"})
            if check.get("state")=="clear":
                _obstacle_tripped_event.clear()
        if cmd == "stop_all":
            send("X")  # auxiliary motor; wheel stop alone does not stop it
        return {"msg": "ack"}

    if cmd == "set_precision":
        want_on = bool(doc.get("on"))
        if want_on != precision_state["on"]:
            toggle_precision()
        return {"msg": "ack", "precision": precision_state["on"]}

    if (_first_map_live or os.getenv("ROVER_RTK_MISSION_LIVE")=="1") and cmd in ("third_motor", "set_third_speed"):
        return {"msg": "error", "data": "first-map mode blocks auxiliary motor commands"}
    if cmd == "third_motor":
        direction = doc.get("dir")
        code = {"up": "U", "down": "D"}.get(direction)
        if code is None:
            return {"msg": "error", "data": "bad direction"}
        duration = min(float(doc.get("duration", 1.0)), BRIDGE_MAX_PULSE_S)
        _log_motion_pulse("third_motor", direction, duration)
        send(code)
        threading.Timer(duration, lambda: send("X")).start()
        return {"msg": "ack"}

    if cmd == "set_third_speed":
        code = {"slow": "1", "medium": "2", "fast": "3"}.get(doc.get("speed"))
        if code is None:
            return {"msg": "error", "data": "bad speed"}
        send(code)
        return {"msg": "ack"}

    if cmd == "capture_image":
        scan_id = doc.get("scan_id")
        if scan_id is not None and _local_manual_override:
            return {"msg":"error","data":"LOCAL_MANUAL_OVERRIDE_ACTIVE; scan capture invalidated"}
        if scan_id is not None and (not scan_id or scan_id != _scan_hold()):
            return {"msg": "error", "data": "missing matching arm scan hold"}
        _evict_old_captures()

        color_image, depth_frame, intrinsics, frame_id = get_latest_eye_in_hand_frame()
        if scan_id is not None and _local_manual_override:
            return {"msg":"error","data":"LOCAL_MANUAL_OVERRIDE_ACTIVE; scan capture invalidated"}
        if color_image is None:
            return {"msg": "error", "data": "no color frame available from eye-in-hand camera"}

        ts_ms = int(time.time() * 1000)
        capture_id = f"cap_{ts_ms}"
        color_path = os.path.join(CAPTURES_DIR, f"color_{ts_ms}.jpg")
        depth_vis_path = os.path.join(CAPTURES_DIR, f"depth_{ts_ms}.png")

        if not cv2.imwrite(color_path, color_image):
            return {"msg": "error", "data": "cannot save camera image"}

        depth_u16 = np.asanyarray(depth_frame.get_data())
        depth_vis = cv2.applyColorMap(cv2.convertScaleAbs(depth_u16, alpha=0.03), cv2.COLORMAP_JET)
        cv2.imwrite(depth_vis_path, depth_vis)

        extra = {}
        if scan_id is not None:
            raw = os.path.join(CAPTURES_DIR, f"raw_{ts_ms}.png")
            if not cv2.imwrite(raw, depth_u16):
                return {"msg": "error", "data": "cannot save raw depth"}
            extra = dict(raw_path=raw, camera_serial=left_serial, captured_at=ts_ms/1000,
                         depth_scale_m=depth_frame.get_units(),
                         intrinsics=dict(fx=intrinsics.fx, fy=intrinsics.fy,
                                         ppx=intrinsics.ppx, ppy=intrinsics.ppy,
                                         model=str(intrinsics.model), coeffs=list(intrinsics.coeffs)))

        _captures[capture_id] = {
            **extra,
            "depth_frame": depth_frame,
            "intrinsics": intrinsics,
            "frame_id": frame_id,
            "ts": time.time(),
            "color_path": color_path,
            "depth_path": depth_vis_path,
        }

        return {
            "msg": "capture",
            **extra,
            "capture_id": capture_id,
            "color_image_path": color_path,
            "depth_image_path": depth_vis_path,
            "width": color_image.shape[1],
            "height": color_image.shape[0],
            "frame_id": frame_id,
            "expires_in_s": CAPTURE_TTL_S,
        }

    if cmd == "get_camera_points":
        _evict_old_captures()
        entry = _captures.get(doc.get("capture_id"))
        pixels = doc.get("pixels")
        if entry is None or not isinstance(pixels, list) or not 3 <= len(pixels) <= 512:
            return {"msg": "error", "data": "expired capture or invalid pixel list"}
        intr = entry["intrinsics"]
        points = []
        for pixel in pixels:
            if not isinstance(pixel, list) or len(pixel) != 2 or any(type(v) is not int for v in pixel):
                return {"msg": "error", "data": "integer pixel pairs required"}
            x, y = pixel
            if not (0 <= x < intr.width and 0 <= y < intr.height):
                return {"msg": "error", "data": "pixel out of bounds"}
            d = entry["depth_frame"].get_distance(x, y)
            if np.isfinite(d) and d > 0:
                p = rs.rs2_deproject_pixel_to_point(intr, [x, y], d)
                points.append([float(v * 1000) for v in p])
        return {"msg": "camera_points", "points_mm": points,
                "camera_serial": left_serial, "frame_id": entry["frame_id"]}

    if cmd == "get_depth":
        capture_id = doc.get("capture_id")
        entry = _captures.get(capture_id)
        if entry is None:
            return {"msg": "error", "data": f"unknown or expired capture_id {capture_id!r} - call capture_image again"}
        try:
            x, y = int(doc.get("x")), int(doc.get("y"))
        except (TypeError, ValueError):
            return {"msg": "error", "data": "x/y pixel coordinates required"}

        distance_m = entry["depth_frame"].get_distance(x, y)
        if distance_m <= 0:
            return {"msg": "error", "data": f"no valid depth reading at ({x},{y})"}

        return {
            "msg": "depth",
            "capture_id": capture_id,
            "x": x, "y": y,
            "distance_m": distance_m,
            "frame_id": entry["frame_id"],
        }

    if cmd == "log_event":
        task = doc.get("task")
        outcome = doc.get("outcome")
        if not task or outcome not in ("success", "failure", "info"):
            return {"msg": "error", "data": "task is required; outcome must be success/failure/info"}
        record = _log_event(task, outcome, doc.get("notes"), doc.get("capture_id"))
        return {"msg": "logged", **record}

    # ---- Mission-level lifecycle ----

    if cmd == "mission_create":
        return _rtk_save_mission(doc)

    if cmd == "mission_start":
        if "mission_id" in doc or os.getenv("ROVER_RTK_MISSION_LIVE")=="1":
            return _rtk_activate_agent(doc,"not_started")
        result = _mission.start()
        if "error" in result:
            return {"msg": "error", "data": result["error"]}
        # Tells battery_monitor.py (separate OS process) to zero its
        # mission_wh_consumed counter - see MISSION_ENERGY_RESET_MARKER's
        # comment. Best-effort: a logging failure here must not block the
        # mission itself from starting.
        try:
            with open(MISSION_ENERGY_RESET_MARKER, "w") as f:
                json.dump({"ts": time.time()}, f)
        except Exception:
            pass
        return {"msg": "mission_progress", **result}

    if cmd == "mission_pause":
        if "mission_id" in doc and doc["mission_id"]!=_mission.progress()["mission_id"]:
            return {"msg":"error","data":"MISSION_ID_CHANGED"}
        _rtk_revoke_grant()
        with _serial_lock:
            if globals().get("_rtk_session") is not None:
                _rtk_finish("operator_pause", pause=True)
                return {"msg":"mission_progress",**_mission.progress(),"rtk_stop_failed":_rtk_stop_failed}
        result = _mission.pause()
        if "error" in result:
            return {"msg": "error", "data": result["error"]}
        # Pausing the mission actually stops the platform too - this is a
        # safety action, not just a status flag flip. (The arm has no
        # long-lived connection here to stop through - robot_stop/arm_stop
        # on the plugin side handle that by opening their own connection.)
        stop()
        return {"msg": "mission_progress", **result}

    if cmd == "mission_resume":
        if "mission_id" in doc or os.getenv("ROVER_RTK_MISSION_LIVE")=="1":
            return _rtk_activate_agent(doc,"paused")
        result = _mission.resume()
        if "error" in result:
            return {"msg": "error", "data": result["error"]}
        return {"msg": "mission_progress", **result}

    if cmd == "mission_cancel":
        if "mission_id" in doc or os.getenv("ROVER_RTK_MISSION_LIVE")=="1":
            return _rtk_cancel_saved_mission(doc)
        _rtk_revoke_grant()
        with _serial_lock:
            if globals().get("_rtk_session") is not None:
                _rtk_session.hold("operator_cancel","CANCELLED")
                _rtk_finish("operator_cancel", pause=False)
        result = _mission.cancel()
        if "error" in result:
            return {"msg":"error","data":result["error"]}
        stop()  # same reasoning as mission_pause - cancelling stops the platform
        return {"msg": "mission_progress", **result}

    if cmd == "mission_delete":
        return _rtk_delete_mission(doc)

    if cmd == "mission_reset":
        _rtk_revoke_grant()
        result = _mission.reset()
        if "error" in result:
            return {"msg":"error","data":result["error"]}
        return {"msg":"mission_progress",**result}

    # ---- Task-level status ----

    if cmd == "mission_get_progress":
        return {"msg": "mission_progress", **_mission.progress()}

    if cmd == "mission_start_current_task":
        result = _mission.start_current()
        if "error" in result:
            return {"msg": "error", "data": result["error"]}
        return {"msg": "mission_progress", **result}

    if cmd == "mission_complete_task":
        outcome = doc.get("outcome")
        result = _mission.complete_current(outcome, doc.get("notes"))
        if "error" in result:
            return {"msg": "error", "data": result["error"]}

        # Tie mission progress straight into the permanent history log -
        # one tool call from the agent's side covers both, instead of
        # requiring a separate robot_log_event call every time a task
        # finishes.
        completed = result["completed_task"]
        _log_event(
            f"mission:{completed['id']}",
            _OUTCOME_TO_LOG.get(outcome, "info"),
            doc.get("notes"),
            doc.get("capture_id"),
        )
        return {"msg": "mission_progress", **result}

    return {"msg": "error", "data": f"unknown cmd {cmd}"}


class _ControlHTTPHandler(BaseHTTPRequestHandler):
    def _write_json(self, status, payload):
        body = json.dumps(payload).encode()
        self.send_response(status)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        # Plain liveness check - lets the Hermes plugin (or a human with
        # curl) confirm the bridge is up without dispatching a real command.
        if self.path == "/health":
            self._write_json(200, {"msg": "ok", "board": "PL3.7_bridge"})
            return
        self._write_json(404, {"msg": "error", "data": f"unknown path {self.path!r} - GET /health or POST /command"})

    def do_POST(self):
        if self.path != "/command":
            self._write_json(404, {"msg": "error", "data": f"unknown path {self.path!r} - POST /command"})
            return
        length = int(self.headers.get("Content-Length", 0) or 0)
        raw = self.rfile.read(length) if length else b""
        try:
            doc = json.loads(raw.decode() or "{}")
        except json.JSONDecodeError as e:
            self._write_json(400, {"msg": "error", "data": f"invalid JSON body: {e}"})
            return
        try:
            reply = _handle_control_command(doc)
        except Exception as e:
            log_fault("platform_comms", str(e), cmd=doc.get("cmd"))
            reply = {"msg": "error", "data": str(e)}
        self._write_json(400 if reply.get("msg") == "error" else 200, reply)

    def log_message(self, fmt, *args):
        pass  # one line per tool call would drown the console; replies already carry the outcome


class _ControlHTTPServer(ThreadingHTTPServer):
    allow_reuse_address = True
    daemon_threads = True


def start_control_listener():
    server = _ControlHTTPServer((CONTROL_HOST, CONTROL_PORT), _ControlHTTPHandler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    print(f"Control bridge (HTTP) listening on http://{CONTROL_HOST}:{CONTROL_PORT}  (GET /health, POST /command)")

# Metric pilot is disabled until a local installer verifies a physically fixed
# base-facing camera (not the moving wrist camera), unobstructed ROI and reserve.
from metric_motion import MetricController, clearance
_metric_verified = os.environ.get("ROVER_METRIC_FIXED_CAMERA_VERIFIED") == "1"
_metric_reserve = max(0.60, float(os.environ.get("ROVER_METRIC_RESERVE_M", "0.85")))

def _metric_snapshot():
    with frame_lock:
        frames = [(latest_left, depth_scales.get(left_serial), latest_metric_ts)]
        if right_serial is not None:
            frames.append((latest_right, depth_scales.get(right_serial), latest_metric_ts))
    return clearance(frames, time.monotonic(), _metric_reserve, _metric_verified)

def _metric_permitted():
    return RUNNING and not _local_manual_override and not globals().get("_rtk_stop_failed", False) and MODE == "MANUAL" and not maintenance_mode and _metric_verified and not _first_map_live

def _metric_exchange(doc):
    with _serial_lock:
        if not _metric_permitted() or _metric.cancel_event.is_set():
            raise RuntimeError("metric interlock lost")
        arduino.reset_input_buffer()
        arduino.write((json.dumps(doc, separators=(",",":"))+"\n").encode())
        reply = json.loads(arduino.readline().decode())
        if reply.get("msg") != "metric":
            raise RuntimeError("metric firmware unavailable")
        return reply

def _metric_halt():
    with _serial_lock:
        if not maintenance_mode:
            arduino.write(b"S\n")

_metric = MetricController(_metric_snapshot, _metric_exchange, _metric_halt,
                           _metric_permitted,
                           os.path.join(os.path.dirname(os.path.abspath(__file__)), "metric_calibration.json"))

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
        frame_ts = latest_frame_ts

    depth_warning = (dL is None or _camera_start_error is not None
                     or is_frame_stale(frame_ts,time.time(),MAX_FRAME_AGE_S)
                     or _obstacle_tripped_event.is_set())
    direct_warning = " — DIRECT RECOVERY / DEPTH " + ("WARNING" if depth_warning else "MONITORING")
    scan_warning = (" — ARM SCAN HOLD / arm may be moving" if _local_manual_override and _scan_hold() else "")
    mode_label.config(text=f"Mode: {MODE}" + (direct_warning if _direct_recovery_active()
                        else " — local priority" if _local_manual_override else "") + scan_warning)
    if dL is not None:
        band_half = int(globals().get("_dyn_band_half", BAND_BASE))
        obs_thr = float(globals().get("_dyn_obs_thresh", THRESH_BASE))

        if dR is None:
            Ld, Cd, Rd, wide, meta = fused_left_center_right(dL, depth_scales[left_serial], band_half)
            has_obs, eL, eR, closest_roi = fused_edges(dL, depth_scales[left_serial], obs_thr)
        else:
            Ld, Cd, Rd, wide, meta = fused_left_center_right(dL, depth_scales[left_serial], band_half, dR, depth_scales[right_serial])
            has_obs, eL, eR, closest_roi = fused_edges(dL, depth_scales[left_serial], obs_thr, dR, depth_scales[right_serial])

        # Autonomous and assisted manual retain the independent depth veto.
        # Explicit local direct recovery keeps the event as a warning only,
        # with short precision jogs and the human checking the swept area.
        stale = is_frame_stale(frame_ts, time.time(), MAX_FRAME_AGE_S)
        if _obstacle_debouncer.update(should_emergency_stop(Cd, closest_roi, STOP_DISTANCE) or stale):
            _depth_trip("stale_depth" if stale else "obstacle")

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

# ================= Unified RTK mission executor =================
# Existing PL process remains the sole base and camera owner. AUTO never uses
# gnss_rtk.MISSION or a vision-only fallback. It requires local authorization.
_rtk_session = None
_rtk_activation_grant = None
_rtk_action_file = None
_rtk_stop_failed = False
_rtk_dispatch_deadline = 0.0
_rtk_last_status = {"state":"IDLE","reason":"no locally reviewed RTK run"}

def _rtk_status():
    session = _rtk_session
    grant=_rtk_activation_grant
    available=bool(grant and time.time()<=grant["expires_at"] and time.monotonic()<=grant["expires_mono"])
    return dict(session.status() if session is not None else _rtk_last_status,
                motion_authorized=session is not None, stop_failed=_rtk_stop_failed,
                agent_activation={"available":available,"mission_id":grant["reviewed"]["mission_id"] if available else None,
                    "operation":grant["reviewed"]["mission_status"] if available else None,
                    "expires_at":grant["expires_at"] if available else None})

def _rtk_fix():
    if not hasattr(gnss_rtk,"state_lock"):
        raise ValueError("GNSS unavailable or disabled")
    with gnss_rtk.state_lock:
        return {"lat":gnss_rtk.lat, "lon":gnss_rtk.lon,
                "heading_deg":gnss_rtk.current_heading, "fix_quality":gnss_rtk.fix_quality,
                "satellites":gnss_rtk.sats, "hdop":gnss_rtk.hdop,
                "heading_quality":gnss_rtk.hpr_quality,
                "fix_ts":gnss_rtk.last_gga_ts, "heading_ts":gnss_rtk.last_hpr_ts,
                "fix_epoch":gnss_rtk.gga_epoch, "heading_epoch":gnss_rtk.hpr_epoch}

def _rtk_depth(policy):
    from platform_clearance import describe_clearance
    with frame_lock:
        left = None if latest_left is None else latest_left.copy()
        right = None if latest_right is None else latest_right.copy()
        stamp = latest_frame_ts
        intr = latest_left_intrinsics
    result = dict(describe_clearance(left,right,depth_scales.get(left_serial),
                depth_scales.get(right_serial),frame_ts=stamp,now=time.time(),
                max_age_s=.35,expect_right=right_serial is not None,band_half=100,
                clearance_m=policy.clearance_m,minimum_valid_fraction=.80),
                frame_timestamp=stamp)
    if policy.detour is not None:
        from rtk_detours import project
        if right_serial is not None:
            raise ValueError("detour projection is commissioned for one camera only")
        if result["fresh"]:
            result["detour_points"] = project(left,intr,policy.detour,depth_scales.get(left_serial),left_serial)
    return result

def _rtk_power_ok(policy):
    # Reuse the existing battery monitor's timestamped observation. Unknown
    # or stale telemetry cannot authorize a physical test.
    try:
        p = Path(os.environ.get("ROVER_PROJECT_DIR",str(Path(__file__).resolve().parent)))
        value = json.loads((p/"battery_state.json").read_text())
        soc, stamp = value.get("soc_percent"), value.get("last_reading_ts")
        from mission_tracker import number
        return (number(soc,policy.min_soc,100) and soc>policy.min_soc
                and number(stamp,time.time()-30,time.time()) and value.get("stale") is not True)
    except (OSError,ValueError,TypeError):
        return False

def _rtk_interlocks(policy):
    return (RUNNING and not _local_manual_override and not _rtk_stop_failed and not maintenance_mode and not _scan_hold()
            and not _native_rgbd and not _first_map_live and os.getenv("ROVER_PHASE4_LIVE")!="1"
            and not _metric.active and not _motion.owner
            and not (_active_timed_drive and _active_timed_drive.is_alive())
            and _drive_pulse.deadline<=time.monotonic()
            and precision_state["on"] is True and not _obstacle_tripped_event.is_set()
            and 0< _rtk_watchdog_ok_at and 0<=time.monotonic()-_rtk_watchdog_ok_at<=3.5
            and _rtk_power_ok(policy))

def _rtk_write(code):
    # Bounded renewal only from the navigator; no public command endpoint.
    global last_cmd
    if (not _rtk_session or MODE!="AUTO" or not _rtk_interlocks(_rtk_session.p)
            or time.time() >= _rtk_dispatch_deadline):
        raise RuntimeError("RTK dispatch interlock or freshness lost")
    if code != last_cmd:
        payload = (code+"\n").encode()
        if arduino.write(payload)!=len(payload):
            raise OSError("short RTK serial write")
        last_cmd = code
        _log_motion_event("send",cmd=code,owner="rtk_mission")

def _rtk_zero(force=False):
    global last_cmd, _rtk_stop_failed
    _rtk_window.cancel()
    if force or last_cmd!="S":
        try:
            if maintenance_mode or arduino.write(b"S\n")!=2:
                raise OSError("RTK stop write failed")
            last_cmd = "S"
        except Exception:
            # Withhold future heartbeat and motion writes. The independent
            # Arduino comms watchdog must then stop the base.
            _rtk_stop_failed = True
            raise

def _rtk_finish(reason,pause=True):
    global _rtk_session,_rtk_action_file,_rtk_last_status,MODE
    with _serial_lock:
        _rtk_revoke_grant()
        session = _rtk_session
        if session is None:
            return
        _rtk_session = None
        MODE = "MANUAL"
        try:
            _rtk_zero(force=True)
        except Exception as e:
            reason = str(reason)+"; stop unconfirmed: "+str(e)
        finally:
            session.finalize_status(reason,pause,time.time(),_rtk_stop_failed)
            _rtk_last_status = session.status()
            try:
                if pause and _mission.progress()["mission_status"]=="running":
                    _mission.pause(reason)
            finally:
                if _rtk_action_file:
                    _rtk_action_file.close()
                    _rtk_action_file = None

_rtk_window = RtkPulseWindow(_serial_lock,_rtk_write,
                             lambda reason:_rtk_finish(reason,pause=True),time.monotonic)

def _rtk_agent_assist(doc):
    # Nothing here can start/resume a mission, change the destination, or
    # bypass detour/turn/power/pose/depth/stop interlocks. Only an already
    # locally reviewed and explicitly assist-enabled detour can accept it.
    with _serial_lock:
        session=_rtk_session
        try:
            if session is None or MODE!="AUTO" or _rtk_stop_failed:
                raise ValueError("NO_ACTIVE_AUTHORIZED_RTK_RUN")
            session.check_assist(doc,_mission.progress(),time.time(),time.monotonic())
            if not _rtk_interlocks(session.p):
                raise ValueError("LOCAL_INTERLOCK_LOST")
        except (ValueError,TypeError,KeyError) as e:
            return {"msg":"error","data":str(e)}
        try:
            _rtk_zero(force=True)
            session.accept_assist(doc,_mission.progress(),time.time(),time.monotonic())
            return {"msg":"rtk_detour_assist","accepted":True,"motion_dispatched":False,
                    "navigation":session.status()}
        except Exception as e:
            _rtk_finish("agent replan stop/accept failed: "+str(e),pause=True)
            return {"msg":"error","data":str(e)}

def _rtk_revoke_grant():
    global _rtk_activation_grant
    _rtk_activation_grant=None

def _rtk_policy_snapshot():
    project=Path(os.environ.get("ROVER_PROJECT_DIR",str(Path(__file__).resolve().parent)))
    data=(project/"rtk_mission_config.json").read_bytes()
    return RtkPolicy.from_dict(json.loads(data),time.time()),hashlib.sha256(data).hexdigest()

def _rtk_grant_local(reviewed):
    """UI-only: issue a one-use grant for the displayed route, never motion."""
    global _rtk_activation_grant
    with _serial_lock:
        _rtk_revoke_grant()
        if (_local_manual_override or os.getenv("ROVER_RTK_MISSION_LIVE")!="1" or os.getenv("ROVER_GNSS_VO")!="1"
                or MODE!="MANUAL" or last_cmd!="S" or _rtk_session is not None or _rtk_stop_failed):
            raise ValueError("RTK must be locally enabled, stopped and in MANUAL")
        if _mission.progress()!=reviewed or reviewed["mission_status"] not in ("not_started","paused"):
            raise ValueError("mission changed or not ready for local review")
        if not 1<=len(reviewed["tasks_spec"])<=20 or any(t["type"]!="goto" for t in reviewed["tasks_spec"]):
            raise ValueError("agent authorization is for GPS-only routes")
        policy,digest=_rtk_policy_snapshot()
        if not policy.allow_agent_activation:
            raise ValueError("agent activation is not enabled in local commissioning")
        now=time.time()
        duration=min(300,policy.valid_until-now)
        if duration<=0:
            raise ValueError("commissioning expired")
        _rtk_activation_grant={"reviewed":reviewed,"digest":digest,
            "expires_at":now+duration,"expires_mono":time.monotonic()+duration}
        return _rtk_status()["agent_activation"]

def _rtk_activate_agent(doc,expected):
    """Bridge-only start/resume request; cannot generate its own grant."""
    with _serial_lock:
        grant=_rtk_activation_grant
        try:
            current=_mission.progress()
            if not isinstance(doc.get("mission_id"),str) or doc["mission_id"]!=current["mission_id"]:
                raise ValueError("MISSION_ID_CHANGED")
            if (not grant or current!=grant["reviewed"] or current["mission_status"]!=expected
                    or time.time()>grant["expires_at"] or time.monotonic()>grant["expires_mono"]):
                raise ValueError("LOCAL_ROUTE_AUTHORIZATION_REQUIRED")
            # Consume even if readiness fails. Never retry a failed start
            # or resume without a fresh local review.
            _rtk_revoke_grant()
            _rtk_start_local(current,expected_config_digest=grant["digest"])
            return {"msg":"mission_progress",**_mission.progress(),"rtk_motion_authorized":True,
                    "navigation":_rtk_status()}
        except Exception as e:
            return {"msg":"error","data":str(e)}

def _rtk_save_mission(doc):
    with _serial_lock:
        if os.getenv("ROVER_RTK_MISSION_LIVE")=="1" and "expected_mission_id" not in doc:
            return {"msg":"error","data":"read current mission ID and pass expected_mission_id"}
        if "expected_mission_id" in doc:
            before=_mission.progress()
            if doc["expected_mission_id"]!=before["mission_id"]:
                return {"msg":"error","data":"MISSION_ID_CHANGED"}
            tasks=doc.get("tasks")
            if not isinstance(tasks,list) or not 1<=len(tasks)<=20 or any(
                    not isinstance(t,dict) or t.get("type")!="goto" or set(t)!={"id","type","lat","lon","radius_m"} for t in tasks):
                return {"msg":"error","data":"Agent plan must contain 1..20 exact GPS goto tasks"}
            if before["total_tasks"] and before["mission_status"] not in ("completed","cancelled"):
                return {"msg":"error","data":"Delete or finish the saved mission before replacing it"}
        _rtk_revoke_grant()
        result=_mission.create(doc.get("tasks"))
        if "error" in result:
            return {"msg":"error","data":result["error"]}
        return {"msg":"mission_progress",**result}

def _rtk_mission_edit_safe():
    return (_rtk_session is None and MODE=="MANUAL" and last_cmd=="S" and not _rtk_stop_failed
            and not _motion.owner and not _metric.active and _drive_pulse.deadline<=time.monotonic()
            and not (_active_timed_drive and _active_timed_drive.is_alive()))

def _rtk_cancel_saved_mission(doc):
    """Administrative cancel: never issues a stop or other motor command."""
    with _serial_lock:
        current=_mission.progress()
        if not isinstance(doc.get("mission_id"),str) or doc["mission_id"]!=current["mission_id"] or not current["total_tasks"]:
            return {"msg":"error","data":"MISSION_ID_CHANGED_OR_EMPTY"}
        if not _rtk_mission_edit_safe() or current["mission_status"]=="running":
            return {"msg":"error","data":"Robot Operator must pause and confirm stopped before administrative cancellation"}
        _rtk_revoke_grant()
        result=_mission.cancel()
        if "error" in result:
            return {"msg":"error","data":result["error"]}
        return {"msg":"mission_progress",**result}

def _rtk_delete_mission(doc):
    global _rtk_last_status
    with _serial_lock:
        if doc.get("confirm_delete") is not True:
            return {"msg":"error","data":"explicit confirm_delete true required"}
        if not _rtk_mission_edit_safe():
            return {"msg":"error","data":"stop and confirm the platform before deleting the mission"}
        result=_mission.delete(doc.get("mission_id"))
        if "error" in result:
            return {"msg":"error","data":result["error"]}
        _rtk_revoke_grant()
        _rtk_last_status={"state":"IDLE","reason":"mission deleted"}
        return {"msg":"mission_progress",**result}

def _rtk_start_local(reviewed,expected_config_digest=None):
    global _rtk_session,_rtk_action_file,MODE
    _rtk_revoke_grant()
    if os.getenv("ROVER_RTK_MISSION_LIVE")!="1" or os.getenv("ROVER_GNSS_VO")!="1":
        raise ValueError("RTK physical mission mode is not enabled")
    project = Path(os.environ.get("ROVER_PROJECT_DIR",str(Path(__file__).resolve().parent)))
    runtime = Path(os.environ.get("ROVER_RUNTIME_DIR",str(project/".robot_runtime")))
    policy,digest = _rtk_policy_snapshot()
    if expected_config_digest is not None and digest!=expected_config_digest:
        raise ValueError("local commissioning changed after route authorization")
    runtime.mkdir(parents=True,exist_ok=True)
    # Same cooperative transaction lock used by existing rover_control
    # tools, so unrelated arm/drive requests cannot claim this session.
    action = (runtime/"action.lock").open("a")
    try:
        fcntl.flock(action,fcntl.LOCK_EX|fcntl.LOCK_NB)
        with _serial_lock:
            if _local_manual_override or _rtk_session is not None or MODE!="MANUAL" or last_cmd!="S":
                raise ValueError("stop platform and select MANUAL before local RTK review")
            if (runtime/"control.json").exists():
                raise ValueError("release the existing control lease before local RTK review")
            current = _mission.progress()
            if current!=reviewed:
                raise ValueError("mission changed during review")
            fix, depth = _rtk_fix(),_rtk_depth(policy)
            # Only a new local review + fresh, complete depth coverage
            # may acknowledge an earlier obstacle trip. Never auto-resume.
            rtk_depth_check(depth,policy,time.time())
            _obstacle_tripped_event.clear()
            if not _rtk_interlocks(policy):
                raise ValueError("RTK readiness interlock failed: battery, watchdog, precision, depth trip or controller ownership")
            # Run preflight before changing the mission lifecycle. Local
            # approval may start a staged mission or explicitly resume a hold.
            prospective = dict(current,mission_status="running")
            session = RtkMission(prospective,policy,fix,depth,time.time(),time.monotonic())
            _rtk_zero(force=True)
            if current["mission_status"] in ("not_started","paused"):
                ready = _mission.start() if current["mission_status"]=="not_started" else _mission.resume()
                if "error" in ready:
                    raise ValueError(ready["error"])
                if current["mission_status"]=="not_started":
                    try:
                        with open(MISSION_ENERGY_RESET_MARKER,"w") as f:
                            json.dump({"ts":time.time()},f)
                    except Exception:
                        pass
            result = _mission.start_current()
            if "error" in result:
                raise ValueError(result["error"])
            _rtk_action_file, _rtk_session = action, session
            MODE = "AUTO"
    except Exception:
        action.close()
        raise

def _rtk_tick():
    global _rtk_dispatch_deadline
    # Capture depth outside serial lock; identity and interlocks are checked
    # again before any command. Timed stops may acquire the lock independently.
    session = _rtk_session
    if session is None:
        return
    try:
        fix, depth = _rtk_fix(),_rtk_depth(session.p)
        with _serial_lock:
            if _rtk_session is not session:
                return
            result = session.tick(_mission.progress(),fix,depth,time.time(),time.monotonic(),
                                  _rtk_interlocks(session.p))
            code = result["code"]
            if result["state"]=="HOLD":
                _rtk_finish(result["reason"],pause=True)
                return
            if code=="S":
                _rtk_zero()
            else:
                _rtk_dispatch_deadline = min(fix["fix_ts"]+1.0,fix["heading_ts"]+1.0,
                                             depth["frame_timestamp"]+.35)
                if not _rtk_window.renew(code):
                    return
            if result["state"]=="ARRIVED":
                current = _mission.progress()["current_task"]
                saved = _mission.complete_gps(session.mission_id,current["id"],result["arrival"])
                if "error" in saved:
                    raise ValueError(saved["error"])
                # The tracker already atomically persisted arrival; a log
                # failure cannot cause the waypoint to be repeated.
                try:
                    _log_event("mission:"+current["id"],"success","verified RTK arrival",None)
                except Exception:
                    pass
                following = session.advance(saved)
                if following["state"] in ("COMPLETED","AWAIT_ACTION"):
                    _rtk_finish(session.reason,pause=False)
                else:
                    started = _mission.start_current()
                    if "error" in started:
                        raise ValueError(started["error"])
    except Exception as exc:
        with _serial_lock:
            if _rtk_session is session:
                _rtk_finish("rtk_executor_error: "+str(exc),pause=True)

def autonomous_loop():
    while RUNNING:
        try:
            send_heartbeat()
            if _rtk_session is not None:
                _rtk_tick()
        except Exception as exc:
            with _serial_lock:
                if _rtk_session is not None:
                    _rtk_finish("rtk_loop_error: "+str(exc),pause=True)
            print("Control loop:",exc)
        time.sleep(.05)

start_control_listener()
threading.Thread(target=autonomous_loop,daemon=True).start()

# ================= CLEAN EXIT =================
def on_close():
    global RUNNING
    RUNNING = False
    _cancel_active_timed_drive()
    _drive_pulse.cancel()
    stop(reason="app_closing")  # robot movement first, before waiting on battery thread cleanup below
    _battery_stop_event.set()
    if _battery_thread_obj is not None:
        _battery_thread_obj.join(timeout=BATTERY_SHUTDOWN_JOIN_TIMEOUT_S)
        if _battery_thread_obj.is_alive():
            print(">> [battery] monitoring thread did not stop within "
                  f"{BATTERY_SHUTDOWN_JOIN_TIMEOUT_S}s; exiting anyway")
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

