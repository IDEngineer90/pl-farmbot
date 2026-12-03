# align_camera_to_detection.py
# Visual-servos the eye-in-hand camera (mounted at J6) so a LocateAnything
# detection ends up horizontally centered in frame - by jogging J7 (the
# external linear axis the arm's whole body rides left/right on), not by
# re-solving a Cartesian pose. There's no calibrated pixel-to-step
# conversion for J7, so this is a closed-loop nudge-and-recheck: capture,
# detect, see how far off-center the point is, nudge J7 toward it,
# recapture, repeat until centered (or it gives up).
#
# Also drives J8 (this arm's forward/back external axis) to close the
# remaining distance to a centered detection - see
# drive_j8_to_detection() - as the step meant to run after J7 centering.
#
# Standalone module - takes an already-open `teensy` connection and a
# `get_frame` callable (same pattern as planting_sequence.py) instead of
# opening its own, so it can run inside PL3.7.py's process without
# fighting over the Teensy serial port or the single RealSense camera.
# Reuses planting_sequence.detect_seedling_here() for the actual
# capture+LocateAnything call rather than duplicating it.
#
# UNVERIFIED: which physical direction (positive vs negative J7/J8 steps)
# corresponds to "detection is right of center" / "detection is farther
# away" depends on how the camera is mounted relative to each axis's
# positive direction - neither has been confirmed against the real
# hardware yet. If a run makes the error grow instead of shrink, flip
# NUDGE_SIGN (J7) or APPROACH_SIGN (J8).
#
# Why this is its own file rather than living in planting_sequence.py:
# it's meant as a fast test/calibration harness. The __main__ block
# below deliberately does NOT home or run the full 1.ar4 program first -
# it starts from wherever the arm already is (positioned by hand, or
# left over from a previous run_ar4_seedling_program_hardcoded() call),
# so alignment/approach can be iterated on quickly while tuning
# NUDGE_SIGN/APPROACH_SIGN and the tolerances without waiting through
# homing + the whole move sequence each time. Once this is working and
# calibrated, its functions are meant to be imported and called from
# planting_sequence.py's real sequence (same pattern as
# detect_seedling_here()/grasp_point_from_detection() already are) -
# and could similarly serve as a calibration harness for a different
# plant/crop or a different detection service later - though today it
# only reuses planting_sequence.detect_seedling_here() as-is, which
# hardcodes SEEDLING_CATEGORY and the LocateAnything call directly, so
# that reuse would mean either changing SEEDLING_CATEGORY there (affects
# every caller) or giving detect_seedling_here() a category/backend
# parameter - not something this file can already do generically today.

import time

import ar4_home_789_run as ar4
import planting_sequence

IMAGE_WIDTH = 640
CENTER_X = IMAGE_WIDTH / 2

CENTER_TOLERANCE_PX = 15   # stop once the detection is within this many px of center
STEP_PER_NUDGE = 200       # J7 steps per correction move
MAX_ITERATIONS = 15

# Flip to -1 if testing shows nudges move the detection further off-center.
NUDGE_SIGN = 1

DISTANCE_TOLERANCE_MM = 10.0  # stop once within this many mm of target depth
MAX_APPROACH_ITERATIONS = 10

# Flip to -1 if testing shows J8 moves away from the stem instead of toward it.
APPROACH_SIGN = 1


def _run_alignment_loop(teensy, get_frame, correct, max_iterations=MAX_ITERATIONS):
    """Shared loop for both alignment strategies below: capture, detect,
    compute the pixel error, stop once within CENTER_TOLERANCE_PX.
    correct(teensy, detection, error_x) makes the actual J7 move for
    whichever strategy is in use, and returns False to abort early (e.g.
    no usable depth reading) or True to keep iterating.

    Returns True if it converged, False if it ran out of iterations, lost
    the detection, or correct() aborted."""
    for i in range(max_iterations):
        detection = planting_sequence.detect_seedling_here(get_frame)
        if detection is None:
            print("align: no detection - stopping")
            return False

        x = detection["pixel"][0]
        error_x = x - CENTER_X
        print(f"align: iteration {i}, detected x={x:.1f}, error={error_x:+.1f}px")

        if abs(error_x) <= CENTER_TOLERANCE_PX:
            print("align: centered")
            return True

        if not correct(teensy, detection, error_x):
            return False

    print(f"align: gave up after {max_iterations} iterations without centering")
    return False


def align_camera_to_detection(teensy, get_frame, max_iterations=MAX_ITERATIONS):
    """Jog J7 left/right by a fixed step amount each time the detection
    is off-center - see _run_alignment_loop()."""
    def _correct(teensy, detection, error_x):
        steps = NUDGE_SIGN * (STEP_PER_NUDGE if error_x > 0 else -STEP_PER_NUDGE)
        ar4.move_ext_axis_steps(teensy, 7, steps)
        return True
    return _run_alignment_loop(teensy, get_frame, _correct, max_iterations)


def align_camera_to_detection_by_position(teensy, get_frame, max_iterations=MAX_ITERATIONS):
    """Same goal as align_camera_to_detection() - center a LocateAnything
    detection horizontally by moving J7 - but instead of a fixed step
    nudge, uses the detection's actual depth to work out the real
    lateral offset (mm) of the point from the camera's center via
    planting_sequence.grasp_point_from_detection(), and moves J7 by
    exactly that amount in one shot per iteration. J7's "position" unit
    is mm - CE_CMD's J7length in ar4_home_789_run.py sets J7axisLimPos
    directly in the same unit as this robot's mm-scale Cartesian values.

    This replaces a fixed pixel-to-position ratio on purpose: the real
    lateral distance a pixel of error represents isn't constant, it
    scales with how far away the point is (perspective projection) - a
    pixel of error at 1m depth is a much bigger real correction than the
    same pixel error at 10cm - so it has to be computed per-detection
    from depth, not assumed as one calibration constant. See
    _run_alignment_loop() for the shared capture/error/stop logic."""
    def _correct(teensy, detection, error_x):
        grasp = planting_sequence.grasp_point_from_detection(detection)
        if grasp is None:
            print("align: no valid depth reading - stopping")
            return False
        lateral_offset_mm = grasp["x"]  # camera-relative, mm
        _angles, ext = ar4.read_position(teensy)
        current_position = ext[0]  # J7, position unit == mm
        target_position = current_position + NUDGE_SIGN * lateral_offset_mm
        ar4.move_ext_axis_to_position(teensy, 7, target_position)
        return True
    return _run_alignment_loop(teensy, get_frame, _correct, max_iterations)


def drive_j8_to_detection(teensy, get_frame, max_iterations=MAX_APPROACH_ITERATIONS):
    """Meant to run after align_camera_to_detection_by_position() has J7
    centered on the stem: drives J8 (this arm's forward/back external
    axis) to close the remaining distance to it. Same depth-based
    approach as the J7 position alignment - planting_sequence.
    grasp_point_from_detection()'s "z" field is the real mm distance
    still needed (already net of the ~15cm camera-to-J6 offset), and
    J8's "position" unit is mm (CE_CMD's J8length, same convention as
    J7 - see align_camera_to_detection_by_position()).

    Recaptures + redetects each iteration, since moving the arm changes
    the camera's own viewpoint and depth reading. Stops once within
    DISTANCE_TOLERANCE_MM, or if the detection/depth reading is lost, or
    after max_iterations without converging.

    Returns True if it converged, False otherwise."""
    for i in range(max_iterations):
        detection = planting_sequence.detect_seedling_here(get_frame)
        if detection is None:
            print("approach: no detection - stopping")
            return False

        grasp = planting_sequence.grasp_point_from_detection(detection)
        if grasp is None:
            print("approach: no valid depth reading - stopping")
            return False

        distance_mm = grasp["z"]
        print(f"approach: iteration {i}, remaining distance={distance_mm:+.1f}mm")

        if abs(distance_mm) <= DISTANCE_TOLERANCE_MM:
            print("approach: within range")
            return True

        _angles, ext = ar4.read_position(teensy)
        current_position = ext[1]  # J8
        target_position = current_position + APPROACH_SIGN * distance_mm
        ar4.move_ext_axis_to_position(teensy, 8, target_position)

    print(f"approach: gave up after {max_iterations} iterations without reaching target distance")
    return False


def align_and_approach(teensy, get_frame):
    """Convenience wrapper meant to be the one thing planting_sequence.py
    eventually calls: center on the detection (J7, position-based - see
    align_camera_to_detection_by_position()) then close the distance to
    it (J8 - see drive_j8_to_detection()). Skips the approach step if
    centering didn't converge. Returns True only if both steps
    succeeded."""
    if not align_camera_to_detection_by_position(teensy, get_frame):
        return False
    return drive_j8_to_detection(teensy, get_frame)


if __name__ == "__main__":
    # Standalone test: opens its own Teensy + RealSense connections
    # (normally the caller - e.g. PL3.7.py - owns both and passes them
    # in, same as planting_sequence.py's functions).
    import numpy as np
    import pyrealsense2 as rs
    import serial

    _teensy = serial.Serial(ar4.TEENSY_PORT, ar4.TEENSY_BAUD, timeout=1)
    time.sleep(2)
    _teensy.reset_input_buffer()

    _pipeline = rs.pipeline()
    _config = rs.config()
    _config.enable_stream(rs.stream.color, IMAGE_WIDTH, 480, rs.format.bgr8, 30)
    _config.enable_stream(rs.stream.depth, IMAGE_WIDTH, 480, rs.format.z16, 30)
    _align = rs.align(rs.stream.color)
    _pipeline.start(_config)

    _frame_id = [0]

    def _get_frame():
        # wait_for_frames() blocks for a fresh frame every call, so every
        # read here is already new - the counter just satisfies
        # get_frame()'s common (color, depth, intrinsics, frame_id)
        # contract (see planting_sequence.capture_eye_in_hand_frame()).
        frames = _align.process(_pipeline.wait_for_frames())
        color_frame = frames.get_color_frame()
        depth_frame = frames.get_depth_frame()
        _frame_id[0] += 1
        if not color_frame:
            return None, None, None, _frame_id[0]
        return (np.asanyarray(color_frame.get_data()), depth_frame,
                color_frame.profile.as_video_stream_profile().intrinsics, _frame_id[0])

    try:
        align_and_approach(_teensy, _get_frame)
    finally:
        _pipeline.stop()
        _teensy.close()
