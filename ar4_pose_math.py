# ar4_pose_math.py
# Shared pose math for this robot's AR4 v8.1 JSON client (AR4RobotV8/
# ARRobot's get_pose()) - factored out so hand_eye_calibration.py and
# anything that CONSUMES its result (e.g. turning an eye-in-hand camera
# detection into an arm_move_cartesian target) use the exact same
# rotation convention instead of two independently-typed copies that
# could silently drift apart.
#
# Convention (confirmed, not guessed - see hand_eye_calibration.py's
# header comment for the citations): R = Rx(rx) @ Ry(ry) @ Rz(rz), with
# rx/ry/rz in DEGREES over this robot's API. TFx/TFy/TFz/TFrz/TFry/TFrx
# are all 0 in ar4_v8_defaults.json, so arm.get_pose()'s [x,y,z,rx,ry,rz]
# IS the raw J6 flange frame, no extra tool offset applied.

import json

import numpy as np


def rotation_from_pose(rx_deg, ry_deg, rz_deg):
    """R = Rx(rx) @ Ry(ry) @ Rz(rz) - this robot's confirmed pose
    convention."""
    rx, ry, rz = np.deg2rad([rx_deg, ry_deg, rz_deg])
    cx, sx = np.cos(rx), np.sin(rx)
    cy, sy = np.cos(ry), np.sin(ry)
    cz, sz = np.cos(rz), np.sin(rz)
    Rx = np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]])
    Ry = np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]])
    Rz = np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]])
    return Rx @ Ry @ Rz


def euler_from_rotation(R):
    """Inverse of rotation_from_pose() - returns (rx, ry, rz) in degrees
    such that rotation_from_pose(rx, ry, rz) == R. Breaks down only at
    ry = +-90 deg (gimbal lock), which should never occur for a sane
    camera-to-gripper offset."""
    ry = np.arcsin(np.clip(R[0, 2], -1.0, 1.0))
    rx = np.arctan2(-R[1, 2], R[2, 2])
    rz = np.arctan2(-R[0, 1], R[0, 0])
    return tuple(np.degrees([rx, ry, rz]))


def load_handeye_calibration(path):
    """
    Load R_cam2gripper/t_cam2gripper from one specific
    handeye_calibration_result.json written by hand_eye_calibration.py's
    `solve` command. `path` must be given explicitly - that file now
    lives at a per-solve path
    (calibration/hand_eye/session_<id>/solves/<solve_id>/handeye_calibration_result.json),
    not a single fixed project-root file, and `solve` deliberately
    creates a NEW output directory every run rather than overwriting a
    "latest" result (see HAND_EYE_CALIBRATION_README.md: "A passing
    result is a validated numerical CANDIDATE... not automatically
    copied into active controller config") - silently guessing "the
    newest one" here would undermine that deliberate-promotion design.
    Pick the specific solve you've reviewed and trust, and pass its path.

    Returns (R_cam2gripper, t_cam2gripper_mm) as numpy arrays, or None
    if that file doesn't exist / is malformed - callers should degrade
    to a fallback (e.g. planting_sequence.py's old
    CAMERA_TO_JOINT6_OFFSET_MM) rather than crash, same "skip, don't
    fail the whole module" pattern as
    hermes_plugin/rover_control/tools.py's _load_joint_limits().
    """
    try:
        with open(path) as f:
            data = json.load(f)
        if not data.get("quality_passed"):
            return None
        R = np.array(data["R_cam2gripper"], dtype=np.float64)
        t = np.array(data["t_cam2gripper_mm"], dtype=np.float64)
        if R.shape != (3, 3) or t.shape != (3,):
            return None
        return R, t
    except Exception:
        return None


def point_cam_to_base(p_cam_mm, R_cam2gripper, t_cam2gripper, gripper_pose):
    """
    Convert a point seen by the eye-in-hand camera (mm, camera frame -
    e.g. from rs.rs2_deproject_pixel_to_point(...) * 1000) into the
    robot's BASE frame, so it can be used directly as an
    arm_move_cartesian/move_cartesian x/y/z target.

    Chains the two known transforms:
        p_gripper = R_cam2gripper @ p_cam + t_cam2gripper   (hand-eye result)
        p_base    = R_gripper2base @ p_gripper + t_gripper2base  (live FK)

    Parameters:
        p_cam_mm: [x, y, z] point in the camera's own frame, in mm.
        R_cam2gripper, t_cam2gripper: this robot's hand-eye calibration
            result (see load_handeye_calibration()).
        gripper_pose: [x, y, z, rx, ry, rz] (mm/deg) from arm.get_pose(),
            read at THE SAME INSTANT the camera frame used for p_cam_mm
            was captured. This is eye-IN-hand - the camera moves with
            J6, so a stale/mismatched pose here silently produces a
            wrong point with no error raised.

    Returns:
        numpy array [x, y, z] in the robot base frame, mm.
    """
    x, y, z, rx, ry, rz = gripper_pose[:6]
    R_gripper2base = rotation_from_pose(rx, ry, rz)
    t_gripper2base = np.array([x, y, z], dtype=np.float64)

    p_cam = np.asarray(p_cam_mm, dtype=np.float64)
    p_gripper = R_cam2gripper @ p_cam + t_cam2gripper
    return R_gripper2base @ p_gripper + t_gripper2base
