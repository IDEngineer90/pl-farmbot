#!/usr/bin/env python3
"""AR4 eye-in-hand dataset recorder and offline solver; no hardware on import.

capture --config CONFIG: moves only through user-verified poses after confirmation.
solve SESSION: recalculates from saved transforms without connecting hardware.
See HAND_EYE_CALIBRATION_README.md. Result frame is COLOR OPTICAL camera ->
configured hand frame.
"""
from __future__ import annotations
import argparse
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import sys
import time
import uuid
import numpy as np

SCHEMA_VERSION = 2


def utc_now():
    return datetime.now(timezone.utc).isoformat()


def unique_id():
    return datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ') + '_' + uuid.uuid4().hex[:6]


def atomic_bytes(path, data):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(path.name + '.' + uuid.uuid4().hex + '.tmp')
    try:
        with tmp.open('xb') as f:
            f.write(data)
            f.flush()
            os.fsync(f.fileno())
        os.replace(tmp, path)
    finally:
        if tmp.exists():
            tmp.unlink()


def save_json(path, data):
    atomic_bytes(path, (json.dumps(data, indent=2, allow_nan=False) + '\n').encode())


def load_json(path):
    return json.loads(Path(path).read_text())


def finite_vector(value, length):
    a = np.asarray(value, dtype=float)
    if a.shape != (length,) or not np.isfinite(a).all():
        raise ValueError(f'Expected {length} finite numbers')
    return a


def rotation_from_pose(rx_deg, ry_deg, rz_deg):
    # MUST match the real controller: Rx @ Ry @ Rz, API angles in degrees.
    rx, ry, rz = np.deg2rad([rx_deg, ry_deg, rz_deg])
    cx, sx = np.cos(rx), np.sin(rx)
    cy, sy = np.cos(ry), np.sin(ry)
    cz, sz = np.cos(rz), np.sin(rz)
    return (np.array([[1, 0, 0], [0, cx, -sx], [0, sx, cx]]) @
            np.array([[cy, 0, sy], [0, 1, 0], [-sy, 0, cy]]) @
            np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1]]))


def pose_matrix(pose):
    p = finite_vector(pose, 6)
    T = np.eye(4)
    T[:3, :3] = rotation_from_pose(*p[3:])
    T[:3, 3] = p[:3]
    return T


def checked_transform(value):
    T = np.asarray(value, dtype=float)
    if T.shape != (4, 4) or not np.isfinite(T).all():
        raise ValueError('Invalid/nonfinite transform')
    R = T[:3, :3]
    if (not np.allclose(T[3], [0, 0, 0, 1], atol=1e-8) or
            not np.allclose(R.T @ R, np.eye(3), atol=1e-6) or
            not np.isclose(np.linalg.det(R), 1, atol=1e-6)):
        raise ValueError('Transform is not a proper rigid transform')
    return T


def rotation_error_deg(R):
    return float(np.degrees(np.arccos(np.clip((np.trace(R) - 1) / 2, -1, 1))))


def transform_error(A, B):
    return {'translation_mm': float(np.linalg.norm(A[:3, 3] - B[:3, 3])),
            'rotation_deg': rotation_error_deg(A[:3, :3].T @ B[:3, :3])}


def pose_stable(before, after, cfg):
    e = transform_error(pose_matrix(before), pose_matrix(after))
    return (e['translation_mm'] <= cfg['stationary_translation_mm'] and
            e['rotation_deg'] <= cfg['stationary_rotation_deg']), e


def validate_config(cfg):
    for key in ('poses_verified', 'robot_pose_convention_verified',
                'move_joints_blocks_until_complete_verified', 'board_size_measured'):
        if cfg.get(key) is not True:
            raise ValueError(f'Set {key}=true only after checking it on your robot')
    if not cfg.get('camera_serial') or not cfg.get('hand_frame'):
        raise ValueError('Set the J6 camera serial and actual reported hand frame')
    if cfg.get('robot_rotation_convention') != 'Rx@Ry@Rz_degrees':
        raise ValueError('This adapter implements only Rx@Ry@Rz_degrees')
    board = cfg['board']
    if len(board['inner_corners']) != 2 or any(type(x) is not int or x < 3 for x in board['inner_corners']):
        raise ValueError('Board needs two integer inner-corner counts >= 3')
    positives = [('square_size_mm', board['square_size_mm'])]
    positives += [(k, cfg[k]) for k in ('speed_percent', 'settle_s', 'stationary_translation_mm',
                                      'stationary_rotation_deg', 'max_reprojection_error_px')]
    positives += list(cfg['quality'].items())
    for key, value in positives:
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not np.isfinite(value) or value <= 0:
            raise ValueError(f'{key} must be a positive finite number')
    if cfg['speed_percent'] > 100 or type(cfg['discard_frames']) is not int or cfg['discard_frames'] < 5:
        raise ValueError('Invalid speed or discard_frames (minimum 5)')
    if cfg['quality']['min_fit_samples'] < 10 or cfg['quality']['min_validation_samples'] < 3:
        raise ValueError('Require >=10 fitting and >=3 independent validation samples')
    counts = {'fit': 0, 'validation': 0}
    for entry in cfg['poses']:
        finite_vector(entry['joints_deg'], 6)
        if entry.get('role') not in counts:
            raise ValueError('Every pose must have role fit or validation')
        counts[entry['role']] += 1
    for role in counts:
        if counts[role] < cfg['quality']['min_' + role + '_samples']:
            raise ValueError(f'Not enough planned {role} poses')


def detect_board(image, K, distortion, board):
    import cv2
    size = tuple(board['inner_corners'])
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    found, corners = cv2.findChessboardCorners(gray, size,
        cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE)
    if not found:
        return {'detected': False}
    corners = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1),
        (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001))
    points = np.zeros((size[0] * size[1], 3), dtype=np.float64)
    points[:, :2] = np.mgrid[0:size[0], 0:size[1]].T.reshape(-1, 2)
    points *= board['square_size_mm']
    ok, rv, tv = cv2.solvePnP(points, corners, K, distortion)
    record = {'detected': True, 'corners_px': corners.reshape(-1, 2).tolist(), 'pnp_ok': bool(ok)}
    if not ok:
        return record
    T = np.eye(4)
    T[:3, :3] = cv2.Rodrigues(rv)[0]
    T[:3, 3] = tv.reshape(3)
    checked_transform(T)
    projected = cv2.projectPoints(points, rv, tv, K, distortion)[0]
    rms = float(np.sqrt(np.mean(np.sum((projected - corners) ** 2, axis=2))))
    record.update(T_target2cam_mm=T.tolist(), reprojection_rms_px=rms,
                  positive_depth=bool(np.all((T[:3, :3] @ points.T + T[:3, 3:4])[2] > 0)))
    return record


def camera_metadata(profile, rs):
    stream = profile.get_stream(rs.stream.color).as_video_stream_profile()
    intr = stream.get_intrinsics()
    # Never blindly reinterpret other RealSense distortion models as OpenCV's.
    if intr.model not in (rs.distortion.none, rs.distortion.brown_conrady):
        raise ValueError(f'Unsupported direct OpenCV distortion model: {intr.model}; rectify first')
    coeffs = [0.] * 5 if intr.model == rs.distortion.none else list(intr.coeffs)
    return {'serial': profile.get_device().get_info(rs.camera_info.serial_number),
            'frame': 'realsense_color_optical', 'width': intr.width, 'height': intr.height,
            'fps': stream.fps(), 'distortion_model': str(intr.model), 'dist_coeffs': coeffs,
            'camera_matrix': [[intr.fx, 0, intr.ppx], [0, intr.fy, intr.ppy], [0, 0, 1]]}


def read_pose(arm):
    value = arm.get_pose()
    if value is None or len(value) < 6:
        raise RuntimeError('Robot pose unavailable')
    return finite_vector(value[:6], 6).tolist()


def capture_sample(arm, pipe, rs, cfg, session, index, entry, camera):
    import cv2
    name = f'sample_{index:03d}'
    path = session / (name + '.json')
    rec = {'schema_version': SCHEMA_VERSION, 'sample_id': name, 'role': entry['role'],
           'created_utc': utc_now(), 'accepted': False, 'status': 'started',
           'commanded_joints_deg': entry['joints_deg'], 'image': None,
           'actual_joints_deg': None, 'carriage': cfg['carriage'], 'units': 'mm/degrees'}
    save_json(path, rec)
    try:
        before_time = utc_now()
        before = read_pose(arm)
        # Frames are acquired AFTER the pre-capture pose query, with the robot stopped.
        for _ in range(cfg['discard_frames']):
            frames = pipe.wait_for_frames(5000)
        frame = frames.get_color_frame()
        if not frame:
            raise RuntimeError('No color frame')
        image = np.asanyarray(frame.get_data()).copy()
        rec.update(image_host_utc=utc_now(), image_sensor_timestamp_ms=frame.get_timestamp(),
                   image_timestamp_domain=str(frame.get_frame_timestamp_domain()),
                   image_frame_number=frame.get_frame_number())
        # Preserve the image even if a later pose query/detection fails.
        ok, encoded = cv2.imencode('.png', image)
        if not ok:
            raise RuntimeError('PNG encoding failed')
        atomic_bytes(session / (name + '.png'), encoded.tobytes())
        rec.update(image=name + '.png', arm_pose_before=before, pose_before_utc=before_time)
        save_json(path, rec)
        after = read_pose(arm)
        rec.update(arm_pose_after=after, pose_after_utc=utc_now(), T_gripper2base_mm=pose_matrix(after).tolist())
        stable, error = pose_stable(before, after, cfg)
        rec['stationarity'] = error
        # API support differs between client versions; commanded != measured joints.
        getter = getattr(arm, 'get_joints', None)
        if getter:
            try:
                rec['actual_joints_deg'] = finite_vector(getter(), 6).tolist()
            except Exception as exc:
                rec['joint_read_note'] = str(exc)
        else:
            rec['joint_read_note'] = 'get_joints not exposed by this client'
        board = detect_board(image, np.asarray(camera['camera_matrix'], dtype=float),
                             np.asarray(camera['dist_coeffs'], dtype=float), cfg['board'])
        rec['board'] = board
        reasons = []
        if not stable:
            reasons.append('robot_pose_changed_during_capture')
        if not board.get('pnp_ok'):
            reasons.append('board_pose_unavailable')
        elif not board['positive_depth'] or board['reprojection_rms_px'] > cfg['max_reprojection_error_px']:
            reasons.append('board_pose_quality_failed')
        rec.update(accepted=not reasons, status='accepted' if not reasons else 'rejected', reasons=reasons)
        if not stable:
            raise RuntimeError('Robot pose changed during capture; aborting further motion')
        return rec
    except BaseException as exc:
        rec.update(status='error', error=f'{type(exc).__name__}: {exc}')
        raise
    finally:
        save_json(path, rec)


def cleanup(arm, pipe):
    errors = []
    # Stop the ARM first; every cleanup is independently attempted.
    actions = []
    if arm is not None:
        actions.append(('arm.stop', arm.stop))
    if pipe is not None:
        actions.append(('camera.stop', pipe.stop))
    if arm is not None:
        actions.append(('arm.disconnect', arm.disconnect))
    for name, action in actions:
        try:
            action()
        except BaseException as exc:
            errors.append(f'{name}: {type(exc).__name__}: {exc}')
    return errors


def capture(config_path):
    cfg = load_json(config_path)
    validate_config(cfg)
    # Import only for hardware capture; offline solve never opens a port.
    import cv2
    import pyrealsense2 as rs
    from ar4_v8_client import AR4RobotV8
    root = Path(cfg.get('output_root', 'calibration/hand_eye')).expanduser()
    if not root.is_absolute():
        root = Path(__file__).resolve().parent / root
    session = root.resolve() / ('session_' + unique_id())
    session.mkdir(parents=True, exist_ok=False)
    meta = {'schema_version': SCHEMA_VERSION, 'started_utc': utc_now(), 'state': 'prepared',
            'config': cfg, 'source_sha256': hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
            'versions': {'python': sys.version, 'numpy': np.__version__, 'opencv': cv2.__version__},
            'frames': {'robot_base': cfg['base_frame'], 'hand': cfg['hand_frame'],
                       'camera': 'realsense_color_optical'},
            'units': {'translation': 'mm', 'robot_angles': 'degrees'},
            'robot_rotation_convention': cfg['robot_rotation_convention']}
    save_json(session / 'session.json', meta)
    print(f'Dataset directory: {session}')
    print('Stop PL3.7.py and any Hermes/client process holding the camera or Teensy.')
    print('Home/verify the arm beforehand; keep board, base and X/Y carriage fixed.')
    print(f'This will command {len(cfg["poses"])} verified poses. Paths are not collision-checked here.')
    if input("Type 'yes' to begin physical movement: ").strip().lower() != 'yes':
        meta['state'] = 'cancelled'
        save_json(session / 'session.json', meta)
        return session
    arm = pipe = None
    try:
        pipe = rs.pipeline()
        rcfg = rs.config()
        rcfg.enable_device(cfg['camera_serial'])
        rcfg.enable_stream(rs.stream.color, 640, 480, rs.format.bgr8, 30)
        profile = pipe.start(rcfg)
        camera = camera_metadata(profile, rs)
        if camera['serial'] != cfg['camera_serial']:
            raise RuntimeError('Camera serial mismatch')
        meta.update(camera=camera, state='capturing')
        save_json(session / 'session.json', meta)
        arm = AR4RobotV8(port=cfg['teensy_port'], baudrate=cfg['teensy_baud'], timeout=cfg['robot_timeout_s'])
        if not arm.connect():
            raise RuntimeError('Teensy connection failed')
        read_pose(arm)
        for i, entry in enumerate(cfg['poses'], 1):
            print(f'[{i}/{len(cfg["poses"])}] {entry["role"]}: {entry["joints_deg"]}')
            try:
                result = arm.move_joints(entry['joints_deg'], speed=cfg['speed_percent'])
                # Preserves the uploaded client's documented error convention.
                # Verified blocking completion is a REQUIRED config prerequisite.
                if (not isinstance(result, dict) or not result or result.get('msg') == 'error' or
                        result.get('error') or result.get('success') is False):
                    raise RuntimeError(f'Move failed or completion unknown: {result!r}')
                time.sleep(cfg['settle_s'])
                rec = capture_sample(arm, pipe, rs, cfg, session, i, entry, camera)
                print(f'  {rec["status"]}: {rec.get("reasons", [])}')
            except BaseException as exc:
                save_json(session / f'move_{i:03d}_failure.json', {
                    'utc': utc_now(), 'pose': entry, 'error': f'{type(exc).__name__}: {exc}'})
                raise  # Never advance to another pose after an uncertain move/error.
        meta['state'] = 'capture_complete'
    except BaseException as exc:
        meta.update(state='interrupted' if isinstance(exc, KeyboardInterrupt) else 'capture_error',
                    error=f'{type(exc).__name__}: {exc}')
        raise
    finally:
        meta['cleanup_errors'] = cleanup(arm, pipe)
        meta['finished_utc'] = utc_now()
        save_json(session / 'session.json', meta)
        for error in meta['cleanup_errors']:
            print('Cleanup error:', error, file=sys.stderr)
        print(f'Saved samples remain available in {session}')
    return session


def summarize_errors(errors):
    return {key + '_' + agg: float(fn([e[key] for e in errors]))
            for key in ('translation_mm', 'rotation_deg')
            for agg, fn in [('mean', np.mean), ('max', np.max)]}


def excitation(Gs):
    import cv2
    vectors = [cv2.Rodrigues(Gs[j][:3, :3].T @ Gs[i][:3, :3])[0].reshape(3)
               for i in range(len(Gs)) for j in range(i + 1, len(Gs))]
    singular = np.linalg.svd(np.asarray(vectors), compute_uv=False)
    return {'max_relative_rotation_deg': float(np.degrees(max(np.linalg.norm(v) for v in vectors))),
            'second_to_first_singular_ratio': float(singular[1] / singular[0]) if singular[0] > 1e-12 else 0.}


def evaluate(Gs, Ts, VGs, VTs, X, q):
    X = checked_transform(X)
    pair_errors = []
    for i in range(len(Gs)):
        for j in range(i + 1, len(Gs)):
            A = np.linalg.inv(Gs[j]) @ Gs[i]
            B = Ts[j] @ np.linalg.inv(Ts[i])
            pair_errors.append(transform_error(A @ X, X @ B))
    pair = summarize_errors(pair_errors)
    # Board stays fixed: base_T_board should be constant. Validation poses NEVER fit X.
    boards = [G @ X @ T for G, T in zip(Gs, Ts)]
    center = np.median(np.array([B[:3, 3] for B in boards]), axis=0)
    M = np.sum([B[:3, :3] for B in boards], axis=0)
    U, _, Vt = np.linalg.svd(M)
    ref = np.eye(4)
    ref[:3, :3] = U @ np.diag([1, 1, np.linalg.det(U @ Vt)]) @ Vt
    ref[:3, 3] = center
    heldout = summarize_errors([transform_error(ref, G @ X @ T) for G, T in zip(VGs, VTs)])
    reasons = []
    for label, value, threshold in [
        ('fit_translation_mean', pair['translation_mm_mean'], q['max_fit_translation_mean_mm']),
        ('fit_translation_max', pair['translation_mm_max'], q['max_fit_translation_max_mm']),
        ('fit_rotation_mean', pair['rotation_deg_mean'], q['max_fit_rotation_mean_deg']),
        ('fit_rotation_max', pair['rotation_deg_max'], q['max_fit_rotation_max_deg']),
        ('validation_translation_max', heldout['translation_mm_max'], q['max_validation_translation_mm']),
        ('validation_rotation_max', heldout['rotation_deg_max'], q['max_validation_rotation_deg'])]:
        if value > threshold:
            reasons.append(f'{label}: {value:.6g} > {threshold}')
    return {'passed': not reasons, 'reasons': reasons, 'fit_pair_residuals': pair,
            'heldout_board_errors': heldout, 'T_target2base_reference_mm': ref.tolist()}


def solve(session):
    import cv2
    session = Path(session).resolve()
    meta = load_json(session / 'session.json')
    if meta.get('schema_version') != SCHEMA_VERSION:
        raise ValueError('Unsupported session schema')
    cfg = meta['config']
    q = cfg['quality']
    samples = []
    excluded = []
    for path in sorted(session.glob('sample_*.json')):
        rec = load_json(path)
        if not rec.get('accepted') or rec.get('exclude_from_solve', False):
            excluded.append(path.name)
            continue
        if rec['role'] not in ('fit', 'validation'):
            raise ValueError(f'Invalid sample role: {path}')
        if not (session / rec['image']).is_file():
            raise ValueError(f'Missing source image: {path}')
        G = checked_transform(rec['T_gripper2base_mm'])
        T = checked_transform(rec['board']['T_target2cam_mm'])
        samples.append((path.name, rec['role'], G, T))
    fit = [s for s in samples if s[1] == 'fit']
    val = [s for s in samples if s[1] == 'validation']
    report = {'created_utc': utc_now(), 'session': str(session), 'passed': False,
              'fit_samples': [s[0] for s in fit], 'validation_samples': [s[0] for s in val],
              'excluded_samples': excluded, 'thresholds': q, 'method': 'PARK'}
    run = session / 'solves' / unique_id()
    run.mkdir(parents=True, exist_ok=False)
    try:
        if len(fit) < q['min_fit_samples'] or len(val) < q['min_validation_samples']:
            raise ValueError('Insufficient accepted fit/validation samples; originals retained')
        Gs, Ts = [s[2] for s in fit], [s[3] for s in fit]
        ex = excitation(Gs)
        report['rotation_diversity'] = ex
        if (ex['max_relative_rotation_deg'] < q['min_rotation_span_deg'] or
                ex['second_to_first_singular_ratio'] < q['min_rotation_axis_ratio']):
            raise ValueError('Insufficient rotational diversity; collect different rotation axes')
        R, t = cv2.calibrateHandEye([G[:3, :3] for G in Gs], [G[:3, 3] for G in Gs],
                                   [T[:3, :3] for T in Ts], [T[:3, 3] for T in Ts],
                                   method=cv2.CALIB_HAND_EYE_PARK)
        X = np.eye(4)
        X[:3, :3], X[:3, 3] = R, np.asarray(t).reshape(3)
        metrics = evaluate(Gs, Ts, [s[2] for s in val], [s[3] for s in val], X, q)
        report.update(metrics)
        if metrics['passed']:
            result = {'schema_version': SCHEMA_VERSION, 'created_utc': utc_now(),
                      'R_cam2gripper': X[:3, :3].tolist(), 't_cam2gripper_mm': X[:3, 3].tolist(),
                      'T_cam2gripper_mm': X.tolist(), 'camera_serial': meta['camera']['serial'],
                      'source_frame': meta['frames']['camera'], 'destination_frame': meta['frames']['hand'],
                      'base_frame': meta['frames']['robot_base'], 'translation_units': 'mm',
                      'robot_rotation_convention': meta['robot_rotation_convention'],
                      'samples_used': len(fit), 'validation_samples_used': len(val),
                      'quality_passed': True, 'physical_grasp_verified': False,
                      'validation_report': 'validation_report.json', 'dataset_path': str(session)}
            save_json(run / 'handeye_calibration_result.json', result)
            print('Validated candidate:', run / 'handeye_calibration_result.json')
            print('Not installed into the grasp controller; TCP and physical approach validation still required.')
        else:
            print('Calibration REJECTED:', '; '.join(metrics['reasons']))
    except Exception as exc:
        report.update(passed=False, error=f'{type(exc).__name__}: {exc}')
        print('Calibration REJECTED:', report['error'])
    finally:
        save_json(run / 'validation_report.json', report)
        print('Report:', run / 'validation_report.json')
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest='command', required=True)
    cap = sub.add_parser('capture', help='Collect persistent data; commands physical arm motion')
    cap.add_argument('--config', required=True, type=Path)
    sol = sub.add_parser('solve', help='Offline solve; no robot or camera access')
    sol.add_argument('session', type=Path)
    args = parser.parse_args()
    try:
        if args.command == 'capture':
            path = capture(args.config)
            print(f'Next: python {Path(__file__).name} solve "{path}"')
            return 0
        return 0 if solve(args.session)['passed'] else 2
    except KeyboardInterrupt:
        print('Interrupted; already written samples are retained.', file=sys.stderr)
        return 130
    except Exception as exc:
        print(f'{type(exc).__name__}: {exc}', file=sys.stderr)
        return 1


if __name__ == '__main__':
    sys.exit(main())
