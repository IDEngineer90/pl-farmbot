# Spatial planning phase 1 (read-only)

Copy arm_spatial_config.example.json to arm_spatial_config.json on the Pi. Set the reviewed hand-eye result path, measure the TCP offset from J6 flange in mm, and verify the flange +Z approach and +X finger closing directions before setting verification flags. No default offset is approved.

Set ROVER_OBJECT_PIXELS_URL to a trusted native Moondream adapter endpoint. POST JSON image_base64/object; return JSON {"pixels":[[x,y],...]} with 10–512 integer samples inside the object mask in original image coordinates (not normalized). Adapter is not supplied here; current Ollama caption endpoint does not meet this contract. Reject ambiguous objects in the adapter. Keep base/carriage/arm stationary and homed; pose bracketing is a diagnostic, not a hardware interlock.

Restart PL3.7.py and Hermes after installing changes. Tools: arm_get_tcp_pose, arm_get_object_relative_pose, arm_generate_grasp_candidates. The latter returns two top-down flange poses and pre-grasp poses for elongated objects; never execute these directly. Partial visible geometry may be wrong; no outlier filtering, collision map, IK, or trajectory certification is included. Existing movement tools are unchanged. Do not use this feature for autonomous physical movement. Next phase requires verified robot collision meshes, carriage transforms, scene occupancy, trajectory validation, and exclusive motion execution.

## Read-only camera pose (platform body frame)

`arm_get_camera_pose({})` reports the optical center in metres, `R_body_camera`
(camera right/down/forward to platform forward/left/up), physical camera
pitch/yaw/roll in degrees, the raw AR4 flange pose in mm/degrees, and J1-J9
readback. A level upright forward-facing camera has body attitude zero;
camera attitude uses Rz(yaw) @ Ry(pitch) @ Rx(roll), with positive yaw left and
positive pitch down. The separate flange angles retain the firmware's
Rx @ Ry @ Rz convention. At Euler singularities the camera matrix is
authoritative; yaw and roll are returned as null.

### Parked reference (available for commissioning now)

- Keep the platform and arm physically stationary with the auxiliary equipment
  stopped. The controller must report MANUAL, stopped, no active metric drive,
  and all required calibrated axes READY. A software report is not an
  independent measurement.
- Save the physically checked pose as `navigation_park` with
  `arm_save_position`; its file is
  `$ROVER_RUNTIME_DIR/positions/navigation_park.json`. Copy the actual
  J1-J6 and J7-J9 readbacks into `autonomy_envelope.json`'s `park_joints`
  and `park_ext_axes`. The arm defaults digest must match the saved pose.
- In `localization_config.json`, enter the measured parked
  `R_body_camera`, `t_body_camera_m` (metres), and the wrist camera serial.
  Provisional measurements may remain unverified; the tool labels a matching
  park reading as `parked_reference`, with `camera_geometry_reviewed=false`.
  It does not set any navigation or localization verification flags.
- Install the updated plugin and root `arm_camera_pose.py`. Call
  `arm_get_camera_pose` while parked to inspect the reference, raw flange
  pose and camera attitude. No image capture, movement, or configuration
  writes occur. The live serial and motion epoch are bracketed around two
  checked readbacks; open-loop reported steps do not establish actual position.

### Changing arm or carriage pose (requires reviewed calibration)

The tool composes the parked body-camera transform with the change in the
arm-frame camera transform:
`T_body_camera = T_body_camera_park @ inverse(T_arm_camera_park) @ T_arm_camera`
when the carriage is fixed. `T_arm_camera` comes from the firmware flange
pose and reviewed eye-in-hand transform. It is not valid to apply the flange
angles directly to the camera.

If `arm_spatial_config.json` does not exist, copy the example without
overwriting other commissioning values. After independently measuring and
reviewing the parked camera mount, record the returned `reference_sha256`
under `camera_pose.reference_sha256` and set
`camera_pose.reference_verified` locally. This digest binds the measured
camera, park pose and defaults; changing them invalidates review. Do not
mark an approximate reference reviewed. This flag is independent of the
navigation commissioning flags. Set the explicit reviewed
`handeye_result_path` as described in
[HAND_EYE_CALIBRATION_README.md](HAND_EYE_CALIBRATION_README.md). The result must
pass quality checks and match the live camera serial. At park, the same
tool reports the `handeye_sha256` of that result. A local operator may
record the digest and set `camera_pose.handeye_verified` only after review.
Changing the calibration invalidates review. No TCP verification or guessed
tool offset is needed for this flange-mounted camera diagnostic.

For changed J7/J8/J9, the tool refuses to extrapolate unless
`camera_pose.carriage.verified` and
`camera_pose.carriage.flange_pose_relative_to_carriage` are independently
confirmed. Configure `body_m_per_unit` as a mapping from each calibrated
linear axis name (J7, J8, J9) to the measured body-frame displacement vector
in metres per native firmware external-axis unit. The actual native units,
directions and signs must be measured; no default vectors are provided.
Do not configure a rotary or uninstalled axis as a linear axis. An
unconfigured changed axis, unknown frame relationship or changed reference
is rejected, not treated as zero.

This is a diagnostic reading. It never modifies localization configuration,
the mapper, movement authorizations or the arm, and is not collision
clearance or a feedback interlock. Existing motion paths are unchanged.
Run `python3 -m unittest -v test_arm_camera_pose test_arm_spatial_planning`
for synthetic geometry and readback tests.
