"""Read-only wrist-camera pose diagnostics; never a motion authorization.

Frames: camera optical right/down/forward; platform body forward/left/up.
AR4 flange poses use mm and Rx @ Ry @ Rz degrees. Body translations use m.
"""
import hashlib
import json
import math
from numbers import Real
from pathlib import Path
import time

import numpy as np

from ar4_pose_math import rotation_from_pose
from arm_spatial_planning import rotation, vec


LEVEL_OPTICAL_TO_BODY = np.array([[0., 0., 1.], [-1., 0., 0.], [0., -1., 0.]])
PARK_NAME = "navigation_park"


def digest(value):
    return hashlib.sha256(json.dumps(
        value, sort_keys=True, separators=(",", ":"), allow_nan=False
    ).encode("utf-8")).hexdigest()


def _numeric(value):
    # Inspect original elements before NumPy promotes mixed bool/float lists.
    return all(isinstance(x, Real) and not isinstance(x, (bool, np.bool_))
               for x in np.asarray(value, dtype=object).flat)


def _numbers(value, size):
    if not _numeric(value):
        raise ValueError("expected numeric vector")
    return vec(value, size)


def _rotation(value):
    if not _numeric(value):
        raise ValueError("expected numeric rotation")
    return rotation(value)


def _near(a, b, atol):
    return bool(np.allclose(a, b, atol=atol, rtol=0))


def _snapshot(snap):
    if not isinstance(snap, dict):
        raise ValueError("missing arm snapshot")
    sha = snap.get("config_sha256")
    if not isinstance(sha, str) or len(sha) != 64 or any(
            c not in "0123456789abcdef" for c in sha):
        raise ValueError("arm snapshot has no valid defaults digest")
    if not all(key in snap for key in ("joints", "ext_axes", "pose")):
        raise ValueError("arm snapshot missing J1-J9 or flange pose")
    return (_numbers(snap["joints"], 6), _numbers(snap["ext_axes"], 3),
            _numbers(snap["pose"], 6), sha)


def _attitude(r_body_camera):
    """Physical camera attitude, not optical-axis Euler angles.

    A level, upright, forward-facing optical camera reports 0/0/0.
    R_attitude = Rz(yaw) @ Ry(pitch) @ Rx(roll), in body FLU axes:
    yaw positive left, pitch positive down, roll right-hand about forward.
    At vertical pitch, yaw and roll are not separately identifiable.
    """
    r = _rotation(r_body_camera) @ LEVEL_OPTICAL_TO_BODY.T
    horizontal = math.hypot(r[0, 0], r[1, 0])
    pitch = math.degrees(math.atan2(-r[2, 0], horizontal))
    if horizontal < 1e-8:
        return {"roll_deg": None, "pitch_deg": pitch, "yaw_deg": None,
                "euler_singular": True}
    return {
        "roll_deg": math.degrees(math.atan2(r[2, 1], r[2, 2])),
        "pitch_deg": pitch,
        "yaw_deg": math.degrees(math.atan2(r[1, 0], r[0, 0])),
        "euler_singular": False,
    }


def _handeye(doc, serial):
    if not isinstance(doc, dict) or doc.get("quality_passed") is not True:
        return None
    if doc.get("camera_serial") != serial:
        return None
    try:
        return (_rotation(doc["R_cam2gripper"]),
                _numbers(doc["t_cam2gripper_mm"], 3) / 1000,
                digest(doc))
    except (KeyError, ValueError, TypeError):
        return None


def _carriage_delta(delta, settings):
    # A carriage change must never be treated as part of an arm-only FK
    # delta. Firmware native external-axis units are not assumed to be mm.
    changed = [i for i, value in enumerate(delta) if abs(value) > 1e-6]
    if not changed:
        return np.zeros(3)
    model = settings.get("carriage", {})
    if (not isinstance(model, dict) or model.get("verified") is not True
            or model.get("flange_pose_relative_to_carriage") is not True
            or not isinstance(model.get("body_m_per_unit"), dict)):
        raise ValueError("J7-J9 changed; verified linear carriage model required")
    result = np.zeros(3)
    for i in changed:
        axis = f"J{i + 7}"
        if axis not in model["body_m_per_unit"]:
            raise ValueError(f"{axis} changed; no calibrated body displacement for this axis")
        direction = _numbers(model["body_m_per_unit"][axis], 3)
        if np.linalg.norm(direction) <= 0:
            raise ValueError(f"{axis} displacement must be nonzero")
        result += direction * delta[i]
    return _numbers(result, 3)


def calculate_camera_pose(current, saved, envelope, mount, serial,
                          settings=None, handeye=None):
    """Estimate camera pose from locally recorded configuration and readback.

    A matching parked snapshot can report the measured reference even when
    provisional. Off-park computation requires separately reviewed, hash-bound
    reference geometry and hand-eye calibration. Changed external axes also
    require a measured linear carriage model; no generic carriage model exists.
    """
    settings = {} if settings is None else settings
    if not all(isinstance(x, dict) for x in (saved, envelope, mount, settings)):
        raise ValueError("invalid camera pose configuration")
    if saved.get("name") != PARK_NAME:
        raise ValueError("navigation_park saved position required")
    j, ext, pose, sha = _snapshot(current)
    pj, pext, ppose, psha = _snapshot(saved.get("snapshot"))
    if sha != psha:
        raise ValueError("arm defaults changed since navigation_park was saved")
    ej = _numbers(envelope.get("park_joints"), 6)
    ee = _numbers(envelope.get("park_ext_axes"), 3)
    if not _near(pj, ej, .001) or not _near(pext, ee, .001):
        raise ValueError("saved navigation_park differs from autonomy envelope")
    if not isinstance(serial, str) or not serial or mount.get("camera_serial") != serial:
        raise ValueError("live camera serial does not match parked camera configuration")

    r0 = _rotation(mount.get("R_body_camera"))
    t0 = _numbers(mount.get("t_body_camera_m"), 3)
    reference_hash = digest({
        "name": PARK_NAME, "camera_serial": serial,
        "park_joints": pj.tolist(), "park_ext_axes": pext.tolist(),
        "park_flange_pose_mm_deg": ppose.tolist(), "config_sha256": sha,
        "R_body_camera": r0.tolist(), "t_body_camera_m": t0.tolist(),
    })
    reference_reviewed = (settings.get("reference_verified") is True
                          and settings.get("reference_sha256") == reference_hash)
    he = _handeye(handeye, serial)
    he_hash = he[2] if he is not None else None
    handeye_reviewed = (he is not None and settings.get("handeye_verified") is True
                        and settings.get("handeye_sha256") == he_hash)
    # Only use the parked reference if the flange and all nine axes match.
    parked = (_near(j, pj, .001) and _near(ext, pext, 1e-6)
              and _near(pose, ppose, .001))
    if parked:
        r_body_cam, t_body_cam = r0, t0
        method = "parked_reference"
        reviewed = reference_reviewed
    else:
        if not reference_reviewed:
            raise ValueError("off-park camera pose requires independently reviewed camera reference digest")
        if not handeye_reviewed:
            raise ValueError("off-park camera pose requires reviewed matching hand-eye calibration digest")
        r_fc, t_fc, _ = he
        # Compute the stationary arm frame from the known parked body camera
        # transform, then use the new flange pose. Include carriage translation
        # exactly once, and only under the explicitly calibrated model.
        r_af0, r_af = rotation_from_pose(*ppose[3:]), rotation_from_pose(*pose[3:])
        r_ac0 = r_af0 @ r_fc
        t_ac0 = ppose[:3] / 1000 + r_af0 @ t_fc
        r_ba = r0 @ r_ac0.T
        t_ba = t0 - r_ba @ t_ac0
        r_body_cam = r_ba @ r_af @ r_fc
        t_body_cam = (t_ba + r_ba @ (pose[:3] / 1000 + r_af @ t_fc)
                      + _carriage_delta(ext - pext, settings))
        r_body_cam = _rotation(r_body_cam)
        t_body_cam = _numbers(t_body_cam, 3)
        method = "handeye_relative_to_park"
        reviewed = True

    return {
        "frame": "platform_body_forward_left_up",
        "camera_frame": "optical_right_down_forward",
        "camera_serial": serial, "method": method,
        "camera_position_body_m": t_body_cam.tolist(),
        "R_body_camera": r_body_cam.tolist(),
        "camera_attitude_body_deg": _attitude(r_body_cam),
        "attitude_convention": "ZYX: yaw positive left, pitch positive down, roll right-hand about forward; level forward upright camera is zero",
        "flange_pose_ar4_mm_deg": pose.tolist(),
        "flange_euler_convention": "Rx @ Ry @ Rz",
        "joints_deg": j.tolist(),
        "external_axes_J7_J8_J9": ext.tolist(),
        "matches_navigation_park": parked,
        "reference_sha256": reference_hash,
        "reference_reviewed": reference_reviewed,
        "handeye_sha256": he_hash,
        "handeye_reviewed": handeye_reviewed,
        "camera_geometry_reviewed": reviewed,
        "position_source": "firmware_reported_not_independent_measurement",
        "execution_allowed": False,
        "movement_authorized": False,
        "collision_checked": False,
        "warning": ("Diagnostic only; does not update localization or approve motion."
                    if reviewed else
                    "Provisional parked camera reference; not independently reviewed; do not use for motion."),
    }


def _load(p):
    with Path(p).open(encoding="utf-8") as f:
        return json.load(f)


def _platform(status):
    if (not isinstance(status, dict) or status.get("msg") != "status"
            or status.get("mode") != "MANUAL" or status.get("last_cmd") != "S"
            or status.get("drive_pending") is not False
            or status.get("metric_active") is not False
            or status.get("maintenance_mode") is not False):
        raise ValueError("platform not reporting stopped MANUAL state")
    serial, epoch = status.get("camera_serial"), status.get("motion_epoch")
    if not isinstance(serial, str) or not serial or not isinstance(epoch, str) or not epoch:
        raise ValueError("missing live camera serial or motion epoch")
    return serial, epoch


def read_camera_pose(project, runtime, read_snapshot, read_platform):
    """Read-only orchestration. Caller must hold both cooperative/serial locks."""
    project, runtime = Path(project), Path(runtime)
    saved = _load(runtime / "positions" / (PARK_NAME + ".json"))
    envelope = _load(project / "autonomy_envelope.json")
    mount = _load(project / "localization_config.json")
    spatial_path = project / "arm_spatial_config.json"
    spatial = _load(spatial_path) if spatial_path.exists() else {}
    if not isinstance(spatial, dict):
        raise ValueError("invalid arm_spatial_config.json")
    settings = spatial.get("camera_pose", {})
    handeye = None
    if spatial.get("handeye_result_path"):
        path = Path(spatial["handeye_result_path"]).expanduser()
        if path.is_absolute():
            try:
                handeye = _load(path)
            except (OSError, ValueError):
                pass  # parked provisional measurement is still useful

    before_status = _platform(read_platform())
    before = read_snapshot()
    after = read_snapshot()
    after_status = _platform(read_platform())
    a, b = _snapshot(before), _snapshot(after)
    if (before_status != after_status or a[3] != b[3]
            or before.get("stop_generation") != after.get("stop_generation")
            or before.get("calibration") != after.get("calibration")
            or any(not _near(x, y, .001) for x, y in zip(a[:3], b[:3]))):
        raise ValueError("arm, carriage, platform or camera changed during readback")
    result = calculate_camera_pose(after, saved, envelope, mount,
                                   after_status[0], settings, handeye)
    result["observed_at"] = time.time()
    result["motion_epoch"] = after_status[1]
    return result
