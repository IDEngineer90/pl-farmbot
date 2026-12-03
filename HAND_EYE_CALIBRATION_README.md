# AR4 hand–eye calibration update

This updates the uploaded standalone calibration script. It records a permanent,
reproducible dataset and solves from that dataset offline. It does not install
Hermes tools or implement object pickup. No real robot/camera execution was done
while preparing this package.

## Files and installation

Copy `hand_eye_calibration.py` and `calibration_config.example.json` into the
existing robot project beside `ar4_v8_client.py` (for example
`/home/pi/Desktop/PL`). Keep the project's existing client and firmware.

Dependencies: Python 3.10+, NumPy, OpenCV with calib3d, pyrealsense2, and the
existing AR4 client/serial dependencies. Use the working robot environment;
there is no need to replace its installed OpenCV if these APIs already work.
For a new environment, install `numpy opencv-python pyrealsense2 pyserial`.

Copy the example config to `calibration_config.json`, then edit that copy.
The example contains the original 35 guessed poses, with 30 designated for
fitting and five for validation. These poses are NOT validated for your robot.
Replace/check all positions, the transitions between them, and board visibility.
Prefer adding distinct validation views if the example validation views do not
cover the intended grasp workspace.

Set the actual J6 camera serial, serial port, measured chessboard dimensions,
actual hand/base frame names, and fixed carriage settings. A 9 x 6 inner-corner
board has 10 x 7 squares. Keep board orientation/corner ordering consistent.

Before enabling the four verification flags, check:

- Every pose AND connecting path has clearance; joint limits alone do not prove it.
- `arm.get_pose()` returns mm and degrees with `R = Rx @ Ry @ Rz` and the stated
  hand frame. The original upload asserts that the tool offsets are zero, but
  its referenced firmware and defaults were not supplied with the attachment.
- `move_joints()` blocks until actual motion completion; confirm its reply format
  against your installed `AR4RobotV8`. This revision retains the upload's dict/`msg`
  convention and treats missing/error responses as fatal. An asynchronous ACK-only
  client requires a real completion/status adapter BEFORE capture is enabled.
- The real board square size has been measured.

The pose stability check compares reported Cartesian poses. It cannot detect
mechanical motion that the controller's reported state does not reflect. Use
correctly homed, calibrated axes; fixed carriage/base; and a rigid camera mount.

The camera must report a `none` or `brown_conrady` distortion model for direct
OpenCV use. Other models are explicitly rejected; rectification must be added
for such a stream rather than silently treating coefficients as interchangeable.

## Capture

Stop `PL3.7.py` AND any Hermes/plugin or other process holding the Teensy or
camera connection. This script owns standalone connections during calibration.
Home/verify the arm using your existing procedure first. Keep X/Y carriage,
tracked base, and board stationary for the entire session.

```bash
python hand_eye_calibration.py capture --config calibration_config.json
```

The command prints the exact dataset directory and asks for `yes` before moving.
There is no automatic homing or collision planner. It stops/aborts rather than
advancing after a motion failure, timeout, pose-query error, or observed motion
during capture. Board-detection/quality failures are saved and skipped.

Every attempted sample gets JSON. Every successfully acquired/encoded image is
written as a PNG, including rejected observations. Data are written immediately
using temporary files, fsync, and atomic replacement. An interrupted run retains
completed records; a leftover `started` record is not accepted by the solver.
Atomic writes reduce corruption risk but are not a substitute for disk backups.

## Where data go

The default root is `calibration/hand_eye` **relative to the script's directory**,
not the shell's working directory. An absolute `output_root` overrides this.
Every capture creates a new timestamped folder with a random suffix.

| Relative path | Contents |
|---|---|
| `session_<id>/session.json` | Full config, board dimensions, camera identity/intrinsics/distortion, frames, units, convention, versions, status, cleanup errors |
| `session_<id>/sample_001.png` | Original color image |
| `session_<id>/sample_001.json` | Role, commanded joints, measured joints if supported, before/after poses, transforms, timestamps, sensor frame number, board corners/PnP pose/reprojection error, acceptance or failure |
| `session_<id>/move_001_failure.json` | Failure or interruption at a commanded pose, if any |
| `session_<id>/solves/<solve_id>/validation_report.json` | Counts, included/excluded sample names, diversity, thresholds, fit/validation errors, rejection reasons |
| `session_<id>/solves/<solve_id>/handeye_calibration_result.json` | Written only when numerical validation passes |

`actual_joints_deg` is null with a note if this client does not provide a compatible
`get_joints()`. It never substitutes commanded joints for measured joints.
Raw color images and transforms are enough for this board-based hand–eye solve;
this script does not record raw depth or calibrate gripper TCP.

## Offline calculation and recalculation

Use the exact session path printed by capture:

```bash
python hand_eye_calibration.py solve /home/pi/Desktop/PL/calibration/hand_eye/session_ID
```

No Teensy/RealSense imports or connections are needed for `solve`. Each solve
creates a NEW output directory; no previous result is overwritten. The capture
command deliberately does not activate or automatically solve partial sessions.

To exclude a bad sample, set `"exclude_from_solve": true` in its JSON and rerun
`solve`. Preserve its original image and measurements. The solver uses stored
transforms; changing board dimensions/intrinsics requires recomputing board
poses from images (not implemented as a CLI mode here), not just editing metadata.
Do not change validation samples into fitting samples to make a failed result pass.

## Quality checks

- At least 10 accepted fitting poses and 3 separate validation poses.
- Multiple rotation axes and a minimum rotation span, checked numerically.
- Per-image board reprojection error and positive target depth.
- Finite, proper rotation/rigid-transform matrices.
- Mean and maximum AX=XB errors over fitting-sample pairs.
- Maximum board-position/orientation error on validation poses never used to fit X.

Thresholds in the example are starting values, NOT a promise of grasp accuracy:
fit mean/max translation 5/15 mm, mean/max rotation 1/3 degrees; independent
validation maximum translation 10 mm and rotation 2 degrees. Tighten them for
your task after measuring actual errors. Ten millimetres may be unacceptable
for a small seedling stem. Low residuals cannot rule out all common systematic
errors such as an incorrect physical frame definition.

A symmetric chessboard can have ambiguous corner orientation at very different
views. Inspect saved images/board poses and use consistent board orientation;
if needed use an identifiable ChArUco target with a corresponding detector.
This package implements the original chessboard detector, not ChArUco.

## Using the result for pickup

A passing result is a validated numerical CANDIDATE. It is not automatically
copied into active controller config. It includes `quality_passed: true` and
`physical_grasp_verified: false`. Existing working calibration remains untouched.

`T_cam2gripper_mm` maps a point from **RealSense color optical coordinates** to
the configured reported hand frame. `R_cam2gripper` and `t_cam2gripper_mm` retain
the original script's keys. Euler output was removed: matrices avoid the original
singularity issue and make transform direction explicit.

Your grasp code must load that result, verify camera serial and frame identity,
and compute, with translations consistently in millimetres:

```python
p_hand = R_cam2gripper @ p_color_camera_mm + t_cam2gripper_mm
p_base = R_hand2base_at_capture @ p_hand + t_hand2base_at_capture_mm
```

If depth gives metres, convert to mm. A point in the native depth camera frame
must be transformed into the color optical frame before using this calibration.
Use the arm pose at image capture time. The resulting object point is not itself
a flange movement command: choose grasp orientation and account for the gripper
TCP, then perform reachability/collision checks and controlled approach/lift.
Keeping the carriage fixed simplifies the first pickup; carriage movement needs
its own correct frame relationship in the manipulation code.

Inspect results and validate physical approach accuracy using a known target
before activating a candidate in the actual grasp controller. No grasp-controller
source was supplied, so this package cannot wire that final integration in.

## Tests

```bash
python -m unittest discover -s . -p 'test_hand_eye_calibration.py' -v
```

Tests use synthetic transforms and mocked camera/arm APIs only. They cover known
transform recovery, rejection of bad validation/degenerate motion, persistent
failed samples, interrupted capture, atomic writes, and cleanup order. They do
not validate the physical AR4 client, camera calibration, or collision clearance.
