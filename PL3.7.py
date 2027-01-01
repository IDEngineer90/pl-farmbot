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
import os
import threading
import numpy as np
import pyrealsense2 as rs
import cv2
import tkinter as tk
import time
import serial
# GNSS opens serial at import time. Telemetry and localization are separate opt-ins.
import gnss_telemetry
import hybrid_navigation
if os.getenv("ROVER_RTAB_RGBD")=="1" and os.getenv("ROVER_GNSS_VO")=="1":
    raise RuntimeError("conflicting localization sources")
from phase4_bridge import MotionWindow
import localization_producer
import planting_sequence
import serial_ports
from mission_tracker import MissionTracker
from fault_log import log_fault


class _GNSSDisabled:
    """Stand-in for unavailable GPS or the legacy AUTO loop in telemetry-only mode."""
    lat = None
    lon = None
    last_gga_ts = 0.0
    last_hpr_ts = 0.0
    fix_quality = 0
    sats = 0
    hdop = None
    MISSION = []
    waypoint_index = 0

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
if gnss_telemetry.gnss_requested(os.environ):
    try:
        import gnss_rtk
    except Exception as exc:
        print("GNSS unavailable:", exc)

# Raw GPS can coexist with RTAB-Map. Never let telemetry-only GPS steer AUTO.
_legacy_gnss = gnss_rtk if gnss_telemetry.legacy_gnss_navigation(os.environ) else _GNSSDisabled()

# ================= CONFIG =================
ARDUINO_BAUD = int(os.environ.get("ARDUINO_BAUD", "115200"))

# Auto-detected (the Arduino identifies itself with "PLBASE" - see the
# 'I' case in IDGPMotorAccelWithDigger.ino), not a fixed /dev/ttyUSBx:
# that numbering isn't stable across reboots/replugs (see
# serial_ports.py). Set the ARDUINO_PORT env var to pin it if
# auto-detection ever picks wrong.
_gps_port = getattr(gnss_rtk, "RTK_PORT", None)
ARDUINO_PORT = serial_ports.find_arduino_port(
    baud=ARDUINO_BAUD, exclude=[_gps_port] if _gps_port else None
)
if _gps_port and os.path.realpath(ARDUINO_PORT) == os.path.realpath(_gps_port):
    raise RuntimeError("GNSS and base Arduino must use different serial ports")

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
arduino = serial.Serial(ARDUINO_PORT, ARDUINO_BAUD, timeout=0.3)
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
                "drive_pending": bool(_motion.owner or
                    (_active_timed_drive and _active_timed_drive.is_alive()) or
                    _drive_pulse.deadline > time.monotonic())}


def send(cmd: str):
    """Send ONLY if changed (prevents Arduino accel reset)."""
    global last_cmd
    with _serial_lock:
        if maintenance_mode or (cmd not in ("S", "X") and _scan_hold()):
            return
        if _first_map_live and cmd in ("U", "D", "1", "2", "3"):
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
    global last_cmd
    with _serial_lock:
        if maintenance_mode:
            return
        _motion.invalidate()
        metric = globals().get("_metric")
        if metric is not None and metric.active:
            metric.cancel()
        if last_cmd != "S" or (metric is not None and metric.active):
            arduino.write(b"S\n")
            last_cmd = "S"
            print(f"{time.time():.3f} >> S  (reason={reason})")
            _log_motion_event("stop", reason=reason)

def _write_navigation(code):
    global last_cmd
    if _scan_hold():
        stop("arm_scan_hold")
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
        if maintenance_mode:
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
        arduino = serial.Serial(ARDUINO_PORT, ARDUINO_BAUD, timeout=0.3)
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
    if _scan_hold() or _first_map_live or os.getenv("ROVER_PHASE4_LIVE") == "1":
        stop("local_arm_request")
        print("Disable phase 4 live mode before using legacy arm programs")
        return
    threading.Thread(target=planting_sequence.run_ar4_homing, daemon=True).start()


def start_dig_sequence():
    """Kick off planting_sequence.run_ar4_dig_sequence() in the
    background so it doesn't block the Tk UI thread while the AR4
    homes/moves."""
    if _scan_hold() or _first_map_live or os.getenv("ROVER_PHASE4_LIVE") == "1":
        stop("local_arm_request")
        print("Disable phase 4 live mode before using legacy arm programs")
        return
    threading.Thread(target=planting_sequence.run_ar4_dig_sequence, args=(send,), daemon=True).start()


def start_ar4_seedling_program():
    """Kick off planting_sequence.run_ar4_seedling_program() in the
    background so it doesn't block the Tk UI thread."""
    if _scan_hold() or _first_map_live or os.getenv("ROVER_PHASE4_LIVE") == "1":
        stop("local_arm_request")
        print("Disable phase 4 live mode before using legacy arm programs")
        return
    threading.Thread(target=planting_sequence.run_ar4_seedling_program,
                      args=(send, get_latest_eye_in_hand_frame), daemon=True).start()


def start_ar4_seedling_program_hardcoded():
    """Kick off planting_sequence.run_ar4_seedling_program_hardcoded() in
    the background - same 10 moves as 1.ar4, hardcoded instead of loaded
    from the file (see that function's docstring for why)."""
    if _scan_hold() or _first_map_live or os.getenv("ROVER_PHASE4_LIVE") == "1":
        stop("local_arm_request")
        print("Disable phase 4 live mode before using legacy arm programs")
        return
    threading.Thread(target=planting_sequence.run_ar4_seedling_program_hardcoded,
                      args=(send, get_latest_eye_in_hand_frame), daemon=True).start()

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

pL, scL = start_camera(left_serial, enable_color=False, enable_infrared=_mapping_feed_enabled)
pipelines[left_serial] = pL
depth_scales[left_serial] = scL
align_left = rs.align(rs.stream.color)

# Start RIGHT if exists
if right_serial is not None:
    pR, scR = start_camera(right_serial)
    pipelines[right_serial] = pR
    depth_scales[right_serial] = scR

latest_left = None
latest_right = None
latest_metric_ts = None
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

if _mapping_feed_enabled or (os.getenv("ROVER_GNSS_VO")=="1" and hasattr(gnss_rtk,"state_lock")):
    try:
        _sensor_worker = localization_producer.start(gnss_rtk,scL,rs, left_serial if _native_rgbd else None)
    except Exception as exc:
        print("Optional localization unavailable:",exc)

def realsense_thread():
    global latest_left, latest_right, latest_frame_ts, latest_metric_ts, RUNNING
    while RUNNING:
        try:
            with camera_reconfig_lock:
                fL = pipelines[left_serial].wait_for_frames()
                # Tag the offer under the restart lock so a pre-capture frame
                # cannot be attributed to the post-capture session.
                acquired = time.time()
                dL = fL.get_depth_frame()
                arrL = np.asanyarray(dL.get_data()).copy() if dL else None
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
                latest_right = arrR
                latest_frame_ts = acquired
                latest_metric_ts = time.monotonic()

        except Exception:
            time.sleep(0.01)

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

def _poll_arduino_watchdog():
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
                if _motion.owner and tripped is not False:
                    stop("phase4_watchdog_invalid")
                if tripped is True:
                    log_fault("arduino_watchdog", "comms watchdog stopped the base Arduino's motors")
                    _log_motion_event("watchdog_tripped")
                    arduino.write(watchdog_clear(ARDUINO_WATCHDOG_PROTOCOL))
        except Exception as e:
            # A serial hiccup here must not take down this thread or
            # anything else - same stance as every other background loop
            # in this file (realsense_thread, the battery thread, etc.).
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
    global MODE
    if _scan_hold():
        return
    MODE = "AUTO" if MODE == "MANUAL" else "MANUAL"
    mode_label.config(text=f"Mode: {MODE}")
    _cancel_active_timed_drive()
    _drive_pulse.cancel()
    stop(reason="mode_toggle")

tk.Button(root, text="Toggle AUTO / MANUAL", width=25, command=toggle_mode).pack(pady=5)

# Precision toggle
precision_state = {"on": False}
def toggle_precision():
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

# Renewable (not accumulating) drive-pulse deadline - see drive_pulse.py
# for why this logic lives in its own module and the full reasoning.
from drive_pulse import DrivePulse
_drive_pulse = DrivePulse(send, lambda: stop(reason="drive_pulse_expired"), BRIDGE_MAX_PULSE_S)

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
    return RUNNING and not _scan_hold() and not maintenance_mode and MODE == "MANUAL" and not _obstacle_tripped_event.is_set()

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
_mission_lock = threading.RLock()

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

def _gps_navigation_config():
    from pathlib import Path
    path = Path(os.environ.get("ROVER_PROJECT_DIR", ".")) / "gnss_navigation_config.json"
    return hybrid_navigation.checked_config(json.loads(path.read_text()))


def _navigation_source():
    gps = gnss_telemetry.snapshot(gnss_rtk)
    cfg = None
    if os.getenv("ROVER_GNSS_NAV") == "1":
        try:
            cfg = _gps_navigation_config()
        except Exception:
            pass
    rtab = False
    try:
        from pathlib import Path
        import robot_navigation as nav
        root = localization_producer.runtime()
        pose = json.loads((root / "localization.json").read_text())
        data = json.loads((root / "local_map.json").read_text())
        nc = json.loads((Path(os.environ.get("ROVER_PROJECT_DIR", ".")) / "navigation_config.json").read_text())
        if pose.get("source") == data.get("source") == "rtabmap" and _native_rgbd:
            nav.checked_map(data)
            nav.checked_pose(pose, data, nc)
            rtab = True
    except Exception:
        pass
    return hybrid_navigation.source(gps, cfg, rtab), rtab


def _handle_control_command(doc):
    global _active_timed_drive
    cmd = doc.get("cmd")

    if cmd == "hello":
        return {"msg": "hello", "board": "PL3.7_bridge"}

    if cmd == "get_gps":
        data = gnss_telemetry.snapshot(gnss_rtk)
        return data if data is not None else {"msg":"error", "data":"GNSS unavailable or disabled"}

    if cmd == "phase4_step":
        clearance = (_survey_sector_clearance() if _first_map_live
                     else _handle_control_command({"cmd":"check_clearance"}))
        from mapping.frame_feed import native_clear

        def common_safe():
            return (_timed_drive_is_safe()
                    and latest_frame_ts and 0<=time.time()-latest_frame_ts<=MAX_FRAME_AGE_S
                    and not (_active_timed_drive and _active_timed_drive.is_alive())
                    and not _drive_pulse.deadline>time.monotonic()
                    and not _metric.active
                    and (_motion.owner or last_cmd=="S"))

        def gps_guard(ticket):
            try:
                if not _native_rgbd:
                    return False
                if ticket["code"] == "S":
                    return True
                cfg = _gps_navigation_config()
                if ticket.get("gps_config") != cfg:
                    return False
                data = gnss_telemetry.snapshot(gnss_rtk)
                depth = _handle_control_command({"cmd":"check_clearance",
                                                 "clearance_m":cfg["clearance_m"]})
                code, _ = hybrid_navigation.decision(data, cfg, ticket["gps_goal"], depth)
                return code == ticket["code"]
            except Exception:
                return False

        with _serial_lock:
            return _motion.step(doc.get("ticket"),
                lambda: common_safe() and clearance.get("state")=="clear",
                native_guard=(lambda ticket: _sensor_worker is not None and
                    native_clear(ticket, _sensor_worker.feed, localization_producer.runtime()))
                    if _native_rgbd else None,
                gps_guard=gps_guard, gps_safe=common_safe)

    if cmd == "get_safe_distance":
        return _metric_snapshot()
    if cmd in ("metric_status", "metric_verify", "metric_position"):
        return _metric.status()
    if cmd == "metric_rotate":
        return {"msg":"error","data":"rotation disabled until swept-volume sensing and angular odometry are installed"}
    if cmd in ("metric_calibrate", "metric_move"):
        if _first_map_live:
            return {"msg": "error", "data": "first-map mode blocks metric commands"}
        with _serial_lock:
            if _active_timed_drive is not None and _active_timed_drive.is_alive():
                return {"msg":"error","data":"timed drive active"}
            if last_cmd not in (None, "S"):
                return {"msg":"error","data":"stop platform first"}
            return _metric.start("calibrate" if cmd=="metric_calibrate" else "move", doc)
    if _metric.active and cmd in ("drive","drive_timed","third_motor","set_third_speed","set_precision","capture_image","enter_maintenance","exit_maintenance"):
        return {"msg":"error","data":"metric job active; stop first"}
    if cmd == "get_navigation_source":
        source, rtab_ready = _navigation_source()
        return {"msg":"navigation_source", "navigation_source":source, "rtabmap_ready":rtab_ready,
                "gps_navigation_live":os.getenv("ROVER_GNSS_NAV") == "1"}

    if cmd == "get_status":
        return {
            "msg": "status",
            **_scan_status(),
            "motion_epoch": _motion.epoch,
            "phase4_live": os.getenv("ROVER_PHASE4_LIVE")=="1",
            "first_map_live": _first_map_live,
            "native_rgbd": _native_rgbd,
            "obstacle_tripped": _obstacle_tripped_event.is_set(),
            "mode": MODE,
            "precision": precision_state["on"],
            "last_cmd": last_cmd,
            "gps_pos_ok": gnss_telemetry.position_ready(gnss_rtk),
            "gps_navigation_live": os.getenv("ROVER_GNSS_NAV") == "1",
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

    if _first_map_live and cmd in ("third_motor", "set_third_speed"):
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
        if scan_id is not None and (not scan_id or scan_id != _scan_hold()):
            return {"msg": "error", "data": "missing matching arm scan hold"}
        _evict_old_captures()

        color_image, depth_frame, intrinsics, frame_id = get_latest_eye_in_hand_frame()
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

    if cmd in ("mission_nav_claim", "mission_nav_release", "mission_nav_step"):
        if cmd == "mission_nav_claim":
            result = _mission.claim_navigation(doc.get("owner"))
        elif cmd == "mission_nav_release":
            result = _mission.release_navigation(doc.get("owner"))
        else:
            result = _mission.navigation_step(
                doc.get("owner"), doc.get("mission_id"), doc.get("index"),
                doc.get("task_id"), doc.get("operation"))
        if "error" in result:
            return {"msg": "error", "data": result["error"]}
        if cmd == "mission_nav_step" and doc.get("operation") == "arrived":
            try:
                _log_event(f"mission:{result['completed_task']['id']}", "success",
                           "verified navigation executor arrival", None)
            except Exception:
                pass  # the persisted mission update is authoritative
        return {"msg": "mission_progress", **result}

    if cmd == "mission_create":
        result = _mission.create(doc.get("tasks"))
        if "error" in result:
            return {"msg": "error", "data": result["error"]}
        return {"msg": "mission_progress", **result}

    if cmd == "mission_start":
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
        result = _mission.resume()
        if "error" in result:
            return {"msg": "error", "data": result["error"]}
        return {"msg": "mission_progress", **result}

    if cmd == "mission_cancel":
        result = _mission.cancel()
        stop()  # same reasoning as mission_pause - cancelling stops the platform
        return {"msg": "mission_progress", **result}

    if cmd == "mission_reset":
        result = _mission.reset()
        if "error" in result:
            return {"msg": "error", "data": result["error"]}
        return {"msg": "mission_progress", **result}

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
            # Serialize mission mutations and observations across bridge clients.
            if str(doc.get("cmd", "")).startswith("mission_"):
                with _mission_lock:
                    reply = _handle_control_command(doc)
            else:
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
        frames = [(latest_left, depth_scales[left_serial], latest_metric_ts)]
        if right_serial is not None:
            frames.append((latest_right, depth_scales[right_serial], latest_metric_ts))
    return clearance(frames, time.monotonic(), _metric_reserve, _metric_verified)

def _metric_permitted():
    return RUNNING and MODE == "MANUAL" and not maintenance_mode and _metric_verified and not _first_map_live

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
start_control_listener()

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

    if dL is not None:
        band_half = int(globals().get("_dyn_band_half", BAND_BASE))
        obs_thr = float(globals().get("_dyn_obs_thresh", THRESH_BASE))

        if dR is None:
            Ld, Cd, Rd, wide, meta = fused_left_center_right(dL, depth_scales[left_serial], band_half)
            has_obs, eL, eR, closest_roi = fused_edges(dL, depth_scales[left_serial], obs_thr)
        else:
            Ld, Cd, Rd, wide, meta = fused_left_center_right(dL, depth_scales[left_serial], band_half, dR, depth_scales[right_serial])
            has_obs, eL, eR, closest_roi = fused_edges(dL, depth_scales[left_serial], obs_thr, dR, depth_scales[right_serial])

        # Same tripwire autonomous_loop() uses, but checked here
        # unconditionally every tick regardless of MODE - manual driving
        # (UI buttons, keyboard, or a bridge/Hermes "drive" pulse) had no
        # obstacle check at all before this; AUTO mode already has its
        # own (richer) copy inside autonomous_loop(), this is a second,
        # independent backstop for it, not a replacement. A stale feed
        # (camera stalled/disconnected) counts as "too close" too - driving
        # blind on an old frame forever is not an acceptable fallback.
        stale = is_frame_stale(frame_ts, time.time(), MAX_FRAME_AGE_S)
        if _obstacle_debouncer.update(should_emergency_stop(Cd, closest_roi, STOP_DISTANCE) or stale):
            _obstacle_tripped_event.set()
            _cancel_active_timed_drive()
            _drive_pulse.cancel()
            stop(reason="stale_depth" if stale else "obstacle")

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

        gps_data = gnss_telemetry.snapshot(gnss_rtk) or {}
        gps_pos_ok = gps_data.get("position_fresh", False)
        heading_ready = gps_data.get("heading_fresh", False)
        fq = gps_data.get("fix_quality", 0)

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
        gps_pos_ok = (_legacy_gnss.lat is not None and _legacy_gnss.lon is not None)
        gga_ts = getattr(_legacy_gnss, "last_gga_ts", 0.0)
        hpr_ts = getattr(_legacy_gnss, "last_hpr_ts", 0.0)
        heading_ready = (hpr_ts > 0.0) and ((now - hpr_ts) < 2.0)
        gps_steer_ok = gps_pos_ok and heading_ready

        new_gga = (gga_ts > 0.0 and gga_ts != last_gga_seen)
        if new_gga:
            last_gga_seen = gga_ts

        # Speed estimate (only when new GGA)
        if gps_pos_ok and new_gga:
            if prev_lat is not None and prev_lon is not None and prev_ts is not None:
                dt = max(0.05, gga_ts - prev_ts)
                d = _legacy_gnss.haversine(prev_lat, prev_lon, _legacy_gnss.lat, _legacy_gnss.lon)
                inst = d / dt
                speed_mps = 0.7 * speed_mps + 0.3 * inst
            prev_lat, prev_lon, prev_ts = _legacy_gnss.lat, _legacy_gnss.lon, gga_ts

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
        if should_emergency_stop(center_dist, closest_roi, STOP_DISTANCE):
            state = "HOLD"
            stop()
            clear_count = 0
            avoid_phase = "TURN"
            avoid_phase_ts = now
            steer_phase = "TURN"
            steer_phase_ts = now
            time.sleep(0.02)
            continue

        fq = getattr(_legacy_gnss, "fix_quality", 0)
        NAV_HOLD, TURN_HOLD = quality_pacing(fq)

        # Update GPS error only when we have new GGA + valid heading
        if gps_steer_ok and new_gga:
            heading = _legacy_gnss.get_heading(_legacy_gnss.lat, _legacy_gnss.lon)
            last_heading = heading

            wp_lat, wp_lon = (
                _legacy_gnss.MISSION[_legacy_gnss.waypoint_index]
                if _legacy_gnss.waypoint_index < len(_legacy_gnss.MISSION)
                else (_legacy_gnss.lat, _legacy_gnss.lon)
            )

            dist_to_wp = _legacy_gnss.haversine(_legacy_gnss.lat, _legacy_gnss.lon, wp_lat, wp_lon)
            last_dist_to_wp = dist_to_wp

            if dist_to_wp < WAYPOINT_RADIUS:
                _legacy_gnss.waypoint_index += 1
                if hasattr(_legacy_gnss, "save_progress"):
                    _legacy_gnss.save_progress(_legacy_gnss.waypoint_index)

                if _legacy_gnss.waypoint_index >= len(_legacy_gnss.MISSION):
                    stop()
                    break

                wp_lat, wp_lon = _legacy_gnss.MISSION[_legacy_gnss.waypoint_index]
                dist_to_wp = _legacy_gnss.haversine(_legacy_gnss.lat, _legacy_gnss.lon, wp_lat, wp_lon)
                last_dist_to_wp = dist_to_wp

            desired_bearing = _legacy_gnss.bearing(_legacy_gnss.lat, _legacy_gnss.lon, wp_lat, wp_lon)
            last_gps_err = float(TURN_SIGN * _legacy_gnss.angle_error(desired_bearing, heading))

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
        if gps_pos_ok and hasattr(_legacy_gnss, "log_event"):
            _legacy_gnss.log_event(
                _legacy_gnss.lat, _legacy_gnss.lon, last_heading, last_dist_to_wp, state,
                center_dist, left_dist, right_dist,
                f"FQ={fq} v={speed_mps:.2f} thr={dyn_thresh:.2f}",
                _legacy_gnss.waypoint_index
            )

        time.sleep(0.02)

threading.Thread(target=autonomous_loop, daemon=True).start()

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
