# planting_sequence.py
# One full plant-in-hole cycle, run after the platform has already reached
# the planting GNSS waypoint (see gnss_rtk.py / mission.json):
#   1. digger assembly drives to its dig spot, bores the hole, retracts
#   2. AR4 arm looks over the seedling area, finds a seedling + its grab point
#   3. arm grabs the seedling, carries it over the (fixed) dug hole
#   4. seedling is lowered/aligned over the hole and released
#
# Combines three subsystems:
#   - digger: separate X/Y/Z + drill-bit motor assembly on the platform.
#             NO FIRMWARE EXISTS FOR THIS YET - digger_* command strings
#             below are placeholders only (loosely follow this project's
#             short-code serial convention from the platform Arduino's
#             F/B/L/R/S commands, see PROJECT_CONTEXT.txt). Replace with
#             whatever the real digger controller ends up expecting.
#   - gripper: servo gripper protocol confirmed against AR4.py's reference
#              Nano gripper handler (SV0P0=closed, SV0P50=open), sent over
#              its own serial port - separate from the Teensy in ar4_moves.py.
#              GRIPPER_PORT below is still a placeholder (TODO).
#   - arm + eye-in-hand vision: ar4_home_789_run.py's move_to_pose() (MJ
#     protocol) + locate_anything.py (confirmed against the live
#     nvidia/LocateAnything Space) for finding the seedling's grab point.
#     Every arm move here takes a `teensy` connection instead of opening
#     its own (this used to go through ar4_moves.py/ar4_teensy.py, a
#     separate serial layer with its own in-memory, non-live position
#     tracking - two connections can't share one Teensy serial port, and
#     that tracking would go stale the moment anything outside this
#     module moved the arm. Callers now open one teensy connection (see
#     ar4_home_789_run.py) and pass it in here.
#
# grasp_point_from_detection() only applies the approximate ~15cm straight-
# line camera-to-joint6 offset noted in project hardware notes - it has NO
# rotation calibration. Treat grab poses as approximate until a real
# hand-eye calibration replaces that offset.

import os
import time

import cv2
import numpy as np
import pyrealsense2 as rs
import serial

import ar4_home_789_run as ar4
import locate_anything

# ================= CONFIG =================

# --- Digging location, in the digger assembly's OWN X/Y axis units ---
DIG_X = 0.0             # TODO: fixed X where the digger sits relative to platform
DIG_Y = 0.0             # TODO: fixed Y where the digger sits relative to platform
DIG_DEPTH_MM = 100.0    # how far the Z axis drives down to dig the hole
DIG_SPIN_TIME_S = 4.0   # how long the drill bit motor runs while at depth

# --- Same physical hole, expressed in the ARM's Cartesian frame (mm) so the
#     AR4 arm can position the seedling over it. Independent from DIG_X/DIG_Y
#     above - the digger and the arm have separate coordinate frames even
#     though they point at the same real-world spot. ---
HOLE_X = 0.0            # TODO
HOLE_Y = 0.0            # TODO
HOLE_APPROACH_Z = 150.0 # TODO: height above the hole to align/hover at
HOLE_DROP_Z = 50.0      # TODO: height to release the seedling at

# --- Seedling search / grab ---
SEEDLING_AREA_POSE = dict(x=200.0, y=0.0, z=250.0, rz=0.0, ry=90.0, rx=0.0)  # TODO: pose that looks over the seedling tray
SEEDLING_CATEGORY = "seedling stem"
PREGRASP_Z_OFFSET_MM = 40.0     # mm above the grasp point to approach from before closing gripper
CAMERA_TO_JOINT6_OFFSET_MM = 150.0  # ~15cm, approximate - see project hardware notes
# Which physical RealSense to use is no longer chosen here - there's
# only one, and PL3.7.py's own left/right ordering logic already picked
# it; see get_latest_eye_in_hand_frame() there and
# capture_eye_in_hand_frame()'s get_frame parameter below.

# ================= DIGGER (X/Y/Z + drill motor assembly) =================
# The digger rides the same base Arduino as platform drive (F/B/L/R/S)
# and the motor-3 auger (_digger_on/_digger_off) - not a separate
# device/port. So these take the same `send` callable PL3.7.py already
# owns a connection for, instead of opening a second serial.Serial to
# the same port (which would either fail to open or cross-talk with
# PL3.7.py's own connection).


def digger_goto_xy(send, x, y):
    """Move the digger assembly to an X/Y position relative to the platform."""
    send(f"DX{x}Y{y}")


def digger_z(send, depth_mm):
    """Drive the digger's Z axis down by depth_mm to dig the hole."""
    send(f"DZ{depth_mm}")


def digger_z_home(send):
    """Retract the digger's Z axis back up."""
    send("DZ0")


def drill_motor(send, on):
    """Turn the drill bit spin motor on/off."""
    send("DR1" if on else "DR0")


def dig_hole(send):
    """Full dig cycle: position over the hole spot, drive down, spin, retract."""
    digger_goto_xy(send, DIG_X, DIG_Y)
    digger_z(send, DIG_DEPTH_MM)
    drill_motor(send, True)
    time.sleep(DIG_SPIN_TIME_S)
    drill_motor(send, False)
    digger_z_home(send)


# ================= GRIPPER =================
# Wiring not decided yet - two options once it is:
#   A) gripper wired straight to a Teensy GPIO pin -> no separate port needed,
#      drop this whole block and instead call ar4_teensy.send("ONX<pin>") /
#      send("OFX<pin>") (confirmed built into AR4_teensy41_sketch_v6.5.ino).
#   B) gripper on its own IO Arduino/Nano (like reference AR4.py's ser2) ->
#      keep this separate serial port, SV0P0/SV0P50 protocol confirmed
#      against that reference implementation.
GRIPPER_PORT = "/dev/ttyUSB1"  # TODO: confirm actual device path
GRIPPER_BAUD = 9600            # TODO: confirm

# Opened lazily (on first gripper_* call), not at import time - this
# module gets imported by PL3.7.py alongside code that doesn't need the
# gripper, and GRIPPER_PORT is still an unconfirmed placeholder. Opening
# it eagerly here would crash that whole import if the port doesn't
# exist yet.
_gripper_ser = None


def _get_gripper_ser():
    global _gripper_ser
    if _gripper_ser is None:
        _gripper_ser = serial.Serial(GRIPPER_PORT, GRIPPER_BAUD, timeout=1)
        time.sleep(2)
    return _gripper_ser


def gripper_close():
    _get_gripper_ser().write(b"SV0P0\n")


def gripper_open():
    _get_gripper_ser().write(b"SV0P50\n")


# ================= EYE-IN-HAND CAMERA =================

def capture_eye_in_hand_frame(get_frame, save_path="eye_frame.jpg", timeout=5.0):
    """Grab one color+depth frame pair from the arm's eye-in-hand
    RealSense (joint 6) via get_frame() - a callable returning
    (color_image_bgr_ndarray, depth_frame, intrinsics, frame_id), e.g.
    PL3.7.py's get_latest_eye_in_hand_frame(). This robot has exactly one
    RealSense camera, shared with PL3.7.py's own obstacle-avoidance
    pipeline rather than opened separately here - see
    get_latest_eye_in_hand_frame()'s docstring for why (opening a second
    pipeline on the same device fails outright, and even keeping color
    continuously enabled on a shared depth pipeline was enough to stall
    frame delivery on this Pi's USB link). get_frame() there does a real,
    synchronous camera reconfigure-and-capture on every call, so each
    call already returns a fresh frame by construction - the retry loop
    below only exists for the case get_frame() legitimately fails to get
    a color frame, not to wait out a stale cache.

    Returns (save_path, depth_frame, color_intrinsics)."""
    deadline = time.time() + timeout
    color_image, depth_frame, intrinsics, _frame_id = get_frame()
    while color_image is None and time.time() < deadline:
        time.sleep(0.1)
        color_image, depth_frame, intrinsics, _frame_id = get_frame()
    if color_image is None:
        raise RuntimeError("No eye-in-hand camera frame available from get_frame() within timeout")

    cv2.imwrite(save_path, color_image)
    return save_path, depth_frame, intrinsics


# ================= SEEDLING VISION =================

def _save_annotated_detection(detection, suffix="_detected"):
    """Save a copy of detection['image_path'] with the detected point
    marked, for visually sanity-checking what LocateAnything returned -
    same idea as locate_anything_run.py's standalone annotated-save."""
    img = cv2.imread(detection["image_path"])
    x, y = int(detection["pixel"][0]), int(detection["pixel"][1])
    cv2.circle(img, (x, y), 6, (0, 0, 255), 3)
    cv2.putText(img, detection["label"], (x + 10, y), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2)
    out_path = os.path.splitext(detection["image_path"])[0] + suffix + ".jpg"
    cv2.imwrite(out_path, img)
    print(f"AR4: saved annotated detection image to {out_path}")
    return out_path


def detect_seedling_here(get_frame):
    """Capture a frame from wherever the arm currently is (no move first -
    see find_seedling() for the version that moves to SEEDLING_AREA_POSE),
    ask LocateAnything for the stem point. get_frame is passed straight
    through to capture_eye_in_hand_frame() - see its docstring.

    When multiple detections come back, picks the CLOSEST one by actual
    depth, not just the first one in LocateAnything's list - the model
    doesn't order results by distance, so blindly taking detections[0]
    could have the arm reach past a nearer object for a farther one.
    Detections with no valid depth reading at their pixel are skipped.

    Returns {"pixel", "label", "depth_frame", "intrinsics", "image_path"}
    or None if nothing usable was detected."""
    img_path, depth_frame, intrinsics = capture_eye_in_hand_frame(get_frame)

    meta = locate_anything.locate(img_path, category=SEEDLING_CATEGORY, task_type="Pointing")
    detections = meta.get("detections", [])
    if not detections:
        return None

    closest_pixel = None
    closest_label = None
    closest_dist = None
    for det in detections:
        px = locate_anything.to_pixels(det["coords"], img_width=640, img_height=480)
        if det["type"] == "box":
            x1, y1, x2, y2 = px
            px = [(x1 + x2) / 2, (y1 + y2) / 2]

        dist_m = depth_frame.get_distance(int(px[0]), int(px[1]))
        if dist_m <= 0:
            continue
        if closest_dist is None or dist_m < closest_dist:
            closest_pixel, closest_label, closest_dist = px, det["label"], dist_m

    if closest_pixel is None:
        return None

    return {"pixel": closest_pixel, "label": closest_label, "depth_frame": depth_frame,
             "intrinsics": intrinsics, "image_path": img_path}


def find_seedling(teensy, get_frame):
    """Move to the seedling search pose, then detect_seedling_here()."""
    ar4.move_to_pose(teensy, **SEEDLING_AREA_POSE)
    return detect_seedling_here(get_frame)


def grasp_point_from_detection(detection):
    """Convert a find_seedling() pixel detection into an approximate grasp
    point (mm, camera-relative XY / arm-relative Z). See module docstring -
    no rotation calibration yet, straight-line offset only."""
    px, py = detection["pixel"]
    depth_frame = detection["depth_frame"]
    intrinsics = detection["intrinsics"]

    dist_m = depth_frame.get_distance(int(px), int(py))
    if dist_m <= 0:
        return None

    cam_x, cam_y, cam_z = rs.rs2_deproject_pixel_to_point(intrinsics, [px, py], dist_m)
    cam_x, cam_y, cam_z = cam_x * 1000.0, cam_y * 1000.0, cam_z * 1000.0

    return {"x": cam_x, "y": cam_y, "z": cam_z - CAMERA_TO_JOINT6_OFFSET_MM}


# ================= SEQUENCE =================

def approach_and_grab_seedling(teensy, get_frame):
    """Find a seedling and grab it. Returns True if a seedling was grabbed."""
    detection = find_seedling(teensy, get_frame)
    if detection is None:
        return False

    grasp = grasp_point_from_detection(detection)
    if grasp is None:
        return False

    gripper_open()
    ar4.move_to_pose(teensy, grasp["x"], grasp["y"], grasp["z"] + PREGRASP_Z_OFFSET_MM,
                      0.0, 90.0, 0.0, speed_type="p", speed_val=30.0)
    ar4.move_to_pose(teensy, grasp["x"], grasp["y"], grasp["z"],
                      0.0, 90.0, 0.0, speed_type="p", speed_val=15.0)
    gripper_close()
    ar4.move_to_pose(teensy, grasp["x"], grasp["y"], grasp["z"] + PREGRASP_Z_OFFSET_MM,
                      0.0, 90.0, 0.0, speed_type="p", speed_val=30.0)
    return True


def move_seedling_to_hole(teensy):
    """Carry the grabbed seedling over the dug hole (fixed position relative to platform)."""
    ar4.move_to_pose(teensy, HOLE_X, HOLE_Y, HOLE_APPROACH_Z, 0.0, 90.0, 0.0,
                      speed_type="p", speed_val=40.0)


def drop_seedling(teensy):
    """Lower into the hole and release."""
    ar4.move_to_pose(teensy, HOLE_X, HOLE_Y, HOLE_DROP_Z, 0.0, 90.0, 0.0,
                      speed_type="p", speed_val=15.0)
    gripper_open()
    ar4.move_to_pose(teensy, HOLE_X, HOLE_Y, HOLE_APPROACH_Z, 0.0, 90.0, 0.0,
                      speed_type="p", speed_val=30.0)


# ================= AR4 .ar4 PROGRAM FILE + DIG/SEEDLING SEQUENCES =================
# Moved here from PL3.7.py so that file stays focused on the base
# platform (drive, RTK, RealSense obstacle avoidance) - this is where
# the rest of the AR4-arm/seedling logic already lived. These still
# don't own the base Arduino connection: the digger's third motor lives
# on that Arduino, not the Teensy, so run_ar4_dig_sequence() and
# run_ar4_seedling_program() take PL3.7.py's send() callable as an
# argument rather than importing/opening their own connection to it.
# Uses ar4_home_789_run.py as-is (own file) for everything Teensy-side -
# these just call its functions, they don't duplicate their logic.
AR4_PROGRAM_1 = os.path.join(os.path.dirname(os.path.abspath(__file__)), "1.ar4")

ar4_sequence_running = False


def _digger_on(send):
    send("3")
    send("D")


def _digger_off(send):
    send("X")


def run_ar4_dig_sequence(send):
    """Home the AR4 arm + external axes, jog J7+J8 together (25000 / 500
    steps) then J9 (1000 steps) into dig position, activate the third
    motor (speed 3, direction down), lower J9 another 75000 steps while
    it runs, stop the third motor, home J9 back out, confirm final J9
    position, move J7 back to absolute step position 100, rotate J1 by
    160 degrees (seedling detection goes here - not implemented yet),
    then rotate J6 (3000 steps) (seedling grab goes here - not
    implemented yet)."""
    global ar4_sequence_running
    if ar4_sequence_running:
        print("AR4 dig sequence already running, ignoring request")
        return
    ar4_sequence_running = True
    try:
        teensy = serial.Serial(ar4.TEENSY_PORT, ar4.TEENSY_BAUD, timeout=1)
        time.sleep(2)
        teensy.reset_input_buffer()
        try:
            print("AR4: homing...")
            pos = ar4.homing(teensy)

            print("AR4: moving J7+J8 together (25000 / 500 steps)...")
            before = pos
            pos = ar4.move_ext_axes_steps(teensy, {7: 25000, 8: 500})
            ar4._check_arm_unchanged(before, pos)

            print("AR4: moving J9 (1000 steps)...")
            before = pos
            pos = ar4.move_ext_axis_steps(teensy, 9, 1000)
            ar4._check_arm_unchanged(before, pos)

            print("AR4 in position - activating third motor...")
            _digger_on(send)
            try:
                print("AR4: moving J9 (75000 steps)...")
                before = pos
                pos = ar4.move_ext_axis_steps(teensy, 9, 75000)
                ar4._check_arm_unchanged(before, pos)
            finally:
                # Always stop the third motor, even if the J9 move above
                # raises (axis fault, corrupted-reply retries exhausted,
                # timeout, etc.) - otherwise it's left running with no
                # stop command ever sent.
                print("Stopping third motor...")
                _digger_off(send)

            print("AR4: homing J9...")
            before = pos
            pos = ar4.home_j9(teensy)
            ar4._check_arm_unchanged(before, pos)
            if abs(pos["R"]) > 0.5:
                print(f"  !! WARNING: J9 homed to {pos['R']:.3f}, not ~0 - check the axis!")

            print("AR4: confirming J9 position...")
            before = pos
            angles, _ext = ar4.read_position(teensy)
            ar4._check_arm_unchanged(before, dict(zip("ABCDEF", angles)))

            print("AR4: moving J to pose (X315.833 Y0.067 Z445.755)...")
            pos = ar4.move_to_pose(teensy, 315.833, 0.067, 445.755, 0.018, 134.977, 0.028, j7=0.00, j8=5.25, j9=0.00)
            print("position reply:", pos)

            print("AR4: moving J to pose (X-451.249 Y165.282 Z175.799)...")
            pos = ar4.move_to_pose(teensy, -451.249, 165.282, 175.799, 110.805, -4.185, -136.164, j7=156.00, j8=5.25, j9=0.00)
            print("position reply:", pos)

            print("AR4: moving J to pose (X-451.249 Y165.282 Z175.799)...")
            pos = ar4.move_to_pose(teensy, -451.249, 165.282, 175.799, 110.805, -4.185, -136.164, j7=0.00, j8=5.25, j9=0.00)
            print("position reply:", pos)

            print("AR4: moving J to pose (X-451.246 Y165.278 Z175.815)...")
            pos = ar4.move_to_pose(teensy, -451.246, 165.278, 175.815, 110.775, -4.178, -136.180, j7=0.00, j8=113.75, j9=0.00)
            print("position reply:", pos)

            print("AR4: moving J to pose (X278.771 Y-314.348 Z-65.675)...")
            pos = ar4.move_to_pose(teensy, 278.771, -314.348, -65.675, 44.065, 97.902, -33.780, j7=212.00, j8=5.25, j9=0.00)
            print("position reply:", pos)

            print("AR4: moving J to pose (X250.554 Y-282.531 Z-204.282)...")
            pos = ar4.move_to_pose(teensy, 250.554, -282.531, -204.282, 44.968, 99.908, -33.127, j7=212.00, j8=5.25, j9=0.00)
            print("position reply:", pos)

            print("AR4: moving J7 to absolute step position 100...")
            before = pos
            pos = ar4.move_ext_axis_to_steps(teensy, 7, 100)
            ar4._check_arm_unchanged(before, pos)

            # detect seedling - functionality to be added later
            print("AR4: rotating J1 by 160 degrees...")
            pos = ar4.move_arm_axis_degrees(teensy, 1, 160)
            print("position reply:", pos)

            print("AR4: rotating J6 (3000 steps)...")
            pos = ar4.move_arm_axis_steps(teensy, 6, 3)
            print("position reply:", pos)
            # grab seedling - functionality to be added later

            print("AR4: rotating J2 by 10 degrees...")
            pos = ar4.move_arm_axis_degrees(teensy, 2, 10)
            print("position reply:", pos)

            print("AR4: rotating J2 back by 10 degrees...")
            pos = ar4.move_arm_axis_degrees(teensy, 2, -10)
            print("position reply:", pos)

            print("AR4: moving J7 to absolute step position 100...")
            before = pos
            pos = ar4.move_ext_axis_to_steps(teensy, 7, 20000)
            ar4._check_arm_unchanged(before, pos)

            print("AR4: rotating J1 by 0 degrees...")
            pos = ar4.move_arm_axis_degrees(teensy, 1, -200)
            print("position reply:", pos)

            print("AR4: rotating J2 by 10 degrees...")
            pos = ar4.move_arm_axis_degrees(teensy, 5, -90)
            print("position reply:", pos)

            print("AR4: rotating J2 by 10 degrees...")
            pos = ar4.move_arm_axis_degrees(teensy, 3, -50)
            print("position reply:", pos)

            print("AR4: rotating J2 by 10 degrees...")
            pos = ar4.move_arm_axis_degrees(teensy, 2, 120)
            print("position reply:", pos)

            print("AR4: rotating J2 back by 10 degrees...")
            pos = ar4.move_arm_axis_degrees(teensy, 2, -120)
            print("position reply:", pos)

            print("AR4: rotating J2 back by 10 degrees...")
            pos = ar4.move_arm_axis_degrees(teensy, 3, 50)
            print("position reply:", pos)

            print("AR4: rotating J2 by 10 degrees...")
            pos = ar4.move_arm_axis_degrees(teensy, 5, 90)
            print("position reply:", pos)

            print("AR4: moving J to pose (X-519.240 Y236.050 Z350.053)...")
            pos = ar4.move_to_pose(teensy, -519.240, 236.050, 350.053, -98.342, 27.011, 131.616)
            print("position reply:", pos)

            print("AR4: moving J to pose (X-377.139 Y149.286 Z349.904)...")
            pos = ar4.move_to_pose(teensy, -377.139, 149.286, 349.904, -98.287, 27.113, 131.779)
            print("position reply:", pos)

            print("AR4: moving J to pose (X401.499 Y-57.605 Z349.904)...")
            pos = ar4.move_to_pose(teensy, 401.499, -57.605, 349.904, 11.332, 74.003, -2.940)
            print("position reply:", pos)
        finally:
            teensy.close()
    finally:
        ar4_sequence_running = False


def run_ar4_homing():
    """Home the AR4 arm + external axes - applies calibration first (no
    motion - sets the StepDeg/axisLimNeg scale every other command
    interprets values against), then drives J9, J7+J8, J2, and
    J1+J3+J4+J5+J6 to their limit switches (see ar4.homing()).

    Separate from run_ar4_dig_sequence()/run_ar4_seedling_program() so
    the seedling program can be run repeatedly without re-homing (and
    re-applying calibration) every time. Call this once per Teensy
    power-up/USB reconnect before running the seedling program without
    it - skipping calibration entirely (not just homing) means RJ/MJ
    moves get computed against the firmware's compiled-default scale
    instead of this robot's real one, which is exactly what caused a
    real incident where an RJ move meant for J7 also drove J3 and J5
    (see ar4_home_789_run.py's UP_CMD comment)."""
    global ar4_sequence_running
    if ar4_sequence_running:
        print("AR4 sequence already running, ignoring request")
        return
    ar4_sequence_running = True
    try:
        teensy = serial.Serial(ar4.TEENSY_PORT, ar4.TEENSY_BAUD, timeout=1)
        time.sleep(2)
        teensy.reset_input_buffer()
        try:
            print("AR4: homing...")
            ar4.homing(teensy)
        finally:
            teensy.close()
    finally:
        ar4_sequence_running = False


def run_ar4_seedling_program(send, get_frame):
    """Load AR4_PROGRAM_1 (1.ar4, same folder as this file) and run
    every command in it - toggling the digger motor with J9's direction
    as it goes (see _digger_on/_digger_off and ar4.run_ar4_program()'s
    on_j9_rising/on_j9_falling) - then find and grab a seedling on the
    same teensy connection. get_frame is PL3.7.py's
    get_latest_eye_in_hand_frame() - see capture_eye_in_hand_frame().

    Does NOT home first - call run_ar4_homing() at least once per Teensy
    power-up/USB reconnect before this, see its docstring for why
    skipping that isn't just "starts from a different position"."""
    global ar4_sequence_running
    if ar4_sequence_running:
        print("AR4 sequence already running, ignoring request")
        return
    ar4_sequence_running = True
    try:
        teensy = serial.Serial(ar4.TEENSY_PORT, ar4.TEENSY_BAUD, timeout=1)
        time.sleep(2)
        teensy.reset_input_buffer()
        try:
            print(f"AR4: loading program {AR4_PROGRAM_1}...")
            commands = ar4.load_ar4_program(AR4_PROGRAM_1)

            print(f"AR4: running {len(commands)} program command(s)...")
            ar4.run_ar4_program(teensy, commands,
                                 on_j9_rising=lambda: _digger_on(send),
                                 on_j9_falling=lambda: _digger_off(send))

            print("AR4: program complete - searching for a seedling...")
            if approach_and_grab_seedling(teensy, get_frame):
                print("AR4: seedling grabbed - carrying to hole...")
                move_seedling_to_hole(teensy)
                drop_seedling(teensy)
            else:
                print("AR4: no seedling found")
        finally:
            teensy.close()
    finally:
        ar4_sequence_running = False


def run_ar4_seedling_program_hardcoded(send, get_frame):
    """Hardcoded copy of 1.ar4's 10 commands, bypassing load_ar4_program()/
    run_ar4_program() (the file-loading path wasn't working). Motor 3 is
    toggled manually at the same J9 rising/falling points
    ar4.run_ar4_program() would have used: on before move 1 (J9 0 ->
    3.00), off before move 4 (J9 785.50 -> 0.00) - wrapped in try/finally
    so the motor still gets stopped if move 2 or 3 raises.

    NOTE: move 1 is the exact pose that already failed with a kinematic
    ("ER") error during testing - hardcoding it here doesn't change
    reachability, only bypasses file loading. See the ER investigation
    (this session) before relying on this actually completing.

    Does NOT home first - call run_ar4_homing() at least once per Teensy
    power-up/USB reconnect before this. get_frame is PL3.7.py's
    get_latest_eye_in_hand_frame() - see capture_eye_in_hand_frame()."""
    global ar4_sequence_running
    if ar4_sequence_running:
        print("AR4 sequence already running, ignoring request")
        return
    ar4_sequence_running = True
    try:
        teensy = serial.Serial(ar4.TEENSY_PORT, ar4.TEENSY_BAUD, timeout=1)
        time.sleep(2)
        teensy.reset_input_buffer()
        try:
            print("AR4: moving J to pose (X315.833 Y0.067 Z445.755, J9=3.00)...")
            pos = ar4.move_to_pose(teensy, 315.833, 0.067, 445.755, 0.018, 134.977, 0.028,
                                    j7=0.00, j8=0.00, j9=3.00)
            print("position reply:", pos)

            print("AR4: moving J to pose (X315.833 Y0.067 Z445.755, J7/J8 extended)...")
            pos = ar4.move_to_pose(teensy, 315.833, 0.067, 445.755, 0.018, 134.977, 0.028,
                                    j7=228.75, j8=175.25, j9=3.00)
            print("position reply:", pos)

            _digger_on(send)
            try:
                print("AR4: moving J to pose (X315.845 Y0.067 Z445.767, J9=785.50)...")
                pos = ar4.move_to_pose(teensy, 315.845, 0.067, 445.767, 0.018, 134.954, 0.028,
                                        j7=228.75, j8=175.25, j9=785.50, speed_val=100)
                print("position reply:", pos)
            finally:
                _digger_off(send)

            print("AR4: moving J to pose (X315.856 Y0.067 Z445.779, J9=0.00)...")
            pos = ar4.move_to_pose(teensy, 315.856, 0.067, 445.779, 0.018, 134.931, 0.028,
                                    j7=228.75, j8=175.25, j9=0.00, speed_val=100)
            print("position reply:", pos)

            print("AR4: moving J to pose (X-284.069 Y142.009 Z141.877)...")
            pos = ar4.move_to_pose(teensy, -284.069, 142.009, 141.877, -95.563, 10.560, 145.853,
                                    j7=228.75, j8=175.25, j9=0.00, speed_val=50)
            print("position reply:", pos)

            print("AR4: moving J to pose (X-284.063 Y142.009 Z141.892)...")
            pos = ar4.move_to_pose(teensy, -284.063, 142.009, 141.892, -95.533, 10.558, 145.871,
                                    j7=0.00, j8=175.25, j9=0.00, speed_val=50)
            print("position reply:", pos)

            print("AR4: moving J to pose (X134.362 Y-288.267 Z141.833)...")
            pos = ar4.move_to_pose(teensy, 134.362, -288.267, 141.833, 45.120, 56.479, -72.439,
                                    j7=300.00, j8=341.25, j9=0.00)
            print("position reply:", pos)

            print("AR4: capturing frame for seedling detection...")
            detection = detect_seedling_here(get_frame)
            if detection is not None:
                _save_annotated_detection(detection)
                grasp = grasp_point_from_detection(detection)
                if grasp is not None:
                    print(f"AR4: driving camera center to detected {detection['label']} location...")
                    pos = ar4.move_to_pose(teensy, grasp["x"], grasp["y"], grasp["z"],
                                            0.0, 90.0, 0.0, speed_type="p", speed_val=30.0)
                    print("position reply:", pos)
                else:
                    print("AR4: detection had no valid depth reading - skipping approach")
            else:
                print("AR4: no seedling detected")

            # OBSERVATION ONLY, for now - stop right here instead of
            # continuing into moves 8-10 / the grab sequence below, so
            # the annotated image + final position can be checked by
            # hand before this gets wired up further.
            print("AR4: observation step complete - stopping here.")
            return

            print("AR4: moving J to pose (X138.985 Y-302.903 Z-223.661)...")
            pos = ar4.move_to_pose(teensy, 138.985, -302.903, -223.661, 60.479, 70.680, -65.968,
                                    j7=300.00, j8=341.25, j9=0.00)
            print("position reply:", pos)

            print("AR4: moving J to pose (X145.617 Y-284.773 Z121.450)...")
            pos = ar4.move_to_pose(teensy, 145.617, -284.773, 121.450, 38.777, 89.593, -30.786,
                                    j7=300, j8=341.25, j9=0.00)
            print("position reply:", pos)

            print("AR4: moving J to pose (X-279.994 Y154.607 Z121.450)...")
            pos = ar4.move_to_pose(teensy, -279.994, 154.607, 121.450, -129.578, 14.530, 117.214,
                                    j7=0.25, j8=186.25, j9=0.00, speed_val=50)
            print("position reply:", pos)

            print("AR4: program complete - searching for a seedling...")
            if approach_and_grab_seedling(teensy, get_frame):
                print("AR4: seedling grabbed - carrying to hole...")
                move_seedling_to_hole(teensy)
                drop_seedling(teensy)
            else:
                print("AR4: no seedling found")
        finally:
            teensy.close()
    finally:
        ar4_sequence_running = False


# ================= FULL PLANTING CYCLE =================

def run_planting_cycle(teensy, send, get_frame):
    """Full sequence for one plant: dig -> find & grab seedling -> carry to hole -> drop.
    `send` is PL3.7.py's base-Arduino command function (same one
    _digger_on/_digger_off/dig_hole() use for the digger, since it's on
    that same connection, not a separate one). get_frame is PL3.7.py's
    get_latest_eye_in_hand_frame() - see capture_eye_in_hand_frame()."""
    dig_hole(send)
    if not approach_and_grab_seedling(teensy, get_frame):
        print("No seedling found - skipping this cycle")
        return False
    move_seedling_to_hole(teensy)
    drop_seedling(teensy)
    return True


if __name__ == "__main__":
    # Standalone test: opens its own connections to the Teensy, the base
    # Arduino, and the RealSense (normally PL3.7.py owns all three and
    # passes send()/get_latest_eye_in_hand_frame() in - see
    # run_planting_cycle()'s docstring). Safe to open the camera directly
    # here since nothing else is holding it open in this standalone case.
    _ARDUINO_PORT = "/dev/ttyUSB0"
    _ARDUINO_BAUD = 9600

    _teensy = serial.Serial(ar4.TEENSY_PORT, ar4.TEENSY_BAUD, timeout=1)
    time.sleep(2)
    _teensy.reset_input_buffer()

    _arduino = serial.Serial(_ARDUINO_PORT, _ARDUINO_BAUD, timeout=1)
    time.sleep(2)
    _last_cmd = [None]

    def _send(cmd):
        if cmd != _last_cmd[0]:
            _arduino.write((cmd + "\n").encode())
            _last_cmd[0] = cmd
            print(">>", cmd)

    _cam_pipeline = rs.pipeline()
    _cam_config = rs.config()
    _cam_config.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
    _cam_config.enable_stream(rs.stream.depth, 640, 480, rs.format.z16, 30)
    _cam_align = rs.align(rs.stream.color)
    _cam_pipeline.start(_cam_config)
    _cam_frame_id = [0]

    def _get_frame():
        # wait_for_frames() blocks for a fresh frame every call, so
        # unlike PL3.7.py's shared/cached version, every read here is
        # already new - the counter just satisfies get_frame()'s common
        # (color, depth, intrinsics, frame_id) contract.
        frames = _cam_align.process(_cam_pipeline.wait_for_frames())
        color_frame = frames.get_color_frame()
        depth_frame = frames.get_depth_frame()
        _cam_frame_id[0] += 1
        if not color_frame:
            return None, None, None, _cam_frame_id[0]
        return (np.asanyarray(color_frame.get_data()), depth_frame,
                color_frame.profile.as_video_stream_profile().intrinsics, _cam_frame_id[0])

    try:
        run_planting_cycle(_teensy, _send, _get_frame)
    finally:
        _cam_pipeline.stop()
        _teensy.close()
