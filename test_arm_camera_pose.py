"""Synthetic readback/geometry tests only; no camera or motor I/O."""
import copy
import json
from pathlib import Path
import tempfile
import unittest

import numpy as np

from arm_camera_pose import LEVEL_OPTICAL_TO_BODY, calculate_camera_pose, read_camera_pose
from ar4_pose_math import rotation_from_pose


class CameraPoseTests(unittest.TestCase):
    def setUp(self):
        self.serial = "wrist"
        self.snap = {
            "joints": [0, -20, 20, 0, -5, 0],
            "ext_axes": [0, 0, 0],
            "pose": [100, 0, 400, 0, 0, 0],
            "config_sha256": "a" * 64, "stop_generation": 4, "calibration": 123,
        }
        self.saved = {"name": "navigation_park", "snapshot": copy.deepcopy(self.snap)}
        self.envelope = {"park_joints": self.snap["joints"][:],
                         "park_ext_axes": self.snap["ext_axes"][:]}
        self.mount = {"verified": False, "camera_serial": self.serial,
                      "R_body_camera": LEVEL_OPTICAL_TO_BODY.tolist(),
                      "t_body_camera_m": [.4, 0, .7]}
        self.handeye = {"quality_passed": True, "camera_serial": self.serial,
                        "R_cam2gripper": LEVEL_OPTICAL_TO_BODY.tolist(),
                        "t_cam2gripper_mm": [10, 0, 0]}
        self.settings = {}

    def estimate(self, current=None):
        return calculate_camera_pose(self.snap if current is None else current,
                                     self.saved, self.envelope, self.mount, self.serial,
                                     self.settings, self.handeye)

    def review(self):
        parked = self.estimate()
        self.settings.update(
            reference_verified=True, reference_sha256=parked["reference_sha256"],
            handeye_verified=True, handeye_sha256=parked["handeye_sha256"],
        )

    def moved(self):
        snap = copy.deepcopy(self.snap)
        snap["joints"][0] = 90
        snap["pose"] = [200, 0, 400, 0, 0, 90]
        return snap

    def test_provisional_park_without_handeye(self):
        self.handeye = None
        out = self.estimate()
        self.assertEqual(out["method"], "parked_reference")
        self.assertEqual(out["camera_position_body_m"], [.4, 0, .7])
        self.assertEqual(out["camera_attitude_body_deg"]["pitch_deg"], 0)
        self.assertEqual(out["camera_attitude_body_deg"]["yaw_deg"], 0)
        self.assertEqual(out["camera_attitude_body_deg"]["roll_deg"], 0)
        self.assertFalse(out["camera_geometry_reviewed"])
        self.assertFalse(out["execution_allowed"])
        self.assertFalse(out["movement_authorized"])

    def test_offpark_requires_review(self):
        with self.assertRaisesRegex(ValueError, "reviewed camera reference"):
            self.estimate(self.moved())

    def test_reviewed_offpark_rigid_transform_and_units(self):
        self.review()
        out = self.estimate(self.moved())
        self.assertEqual(out["method"], "handeye_relative_to_park")
        np.testing.assert_allclose(out["camera_position_body_m"], [.49, .01, .7], atol=1e-9)
        np.testing.assert_allclose(out["R_body_camera"],
                                   rotation_from_pose(0, 0, 90) @ LEVEL_OPTICAL_TO_BODY, atol=1e-9)
        self.assertAlmostEqual(out["camera_attitude_body_deg"]["yaw_deg"], 90)
        self.assertTrue(out["camera_geometry_reviewed"])
        self.assertFalse(out["movement_authorized"])

    def test_body_pitch_not_flange_yaw(self):
        self.mount["R_body_camera"] = (rotation_from_pose(0, 30, 0) @
                                       LEVEL_OPTICAL_TO_BODY).tolist()
        result = self.estimate()["camera_attitude_body_deg"]
        self.assertAlmostEqual(result["pitch_deg"], 30)
        self.assertAlmostEqual(result["yaw_deg"], 0)

    def test_vertical_camera_euler_singularity(self):
        self.mount["R_body_camera"] = (rotation_from_pose(0, 90, 0) @
                                       LEVEL_OPTICAL_TO_BODY).tolist()
        result = self.estimate()["camera_attitude_body_deg"]
        self.assertTrue(result["euler_singular"])
        self.assertIsNone(result["roll_deg"])
        self.assertIsNone(result["yaw_deg"])
        self.assertAlmostEqual(result["pitch_deg"], 90)

    def test_changed_carriage_requires_model(self):
        self.review()
        snap = copy.deepcopy(self.snap)
        snap["ext_axes"][0] = 10
        with self.assertRaisesRegex(ValueError, "carriage model"):
            self.estimate(snap)

    def test_calibrated_j7_j8_applied_once_and_j9_fail_closed(self):
        self.review()
        self.settings["carriage"] = {
            "verified": True, "flange_pose_relative_to_carriage": True,
            "body_m_per_unit": {"J7": [.001, 0, 0], "J8": [0, .002, 0]},
        }
        snap = copy.deepcopy(self.snap)
        snap["ext_axes"] = [10, -5, 0]
        out = self.estimate(snap)
        np.testing.assert_allclose(out["camera_position_body_m"], [.41, -.01, .7], atol=1e-9)
        snap["ext_axes"][2] = 1
        with self.assertRaisesRegex(ValueError, "J9"):
            self.estimate(snap)

    def test_park_and_body_reference_change_invalidates_review(self):
        self.review()
        self.mount["t_body_camera_m"][2] = .71
        self.assertFalse(self.estimate()["reference_reviewed"])
        with self.assertRaisesRegex(ValueError, "reference"):
            self.estimate(self.moved())
        self.envelope["park_joints"][1] = -10
        with self.assertRaisesRegex(ValueError, "autonomy envelope"):
            self.estimate()

    def test_wrong_camera_or_changed_handeye_rejected(self):
        self.review()
        self.handeye["camera_serial"] = "other"
        with self.assertRaisesRegex(ValueError, "hand-eye"):
            self.estimate(self.moved())
        self.handeye["camera_serial"] = self.serial
        self.handeye["t_cam2gripper_mm"][0] = 20
        with self.assertRaisesRegex(ValueError, "hand-eye"):
            self.estimate(self.moved())
        self.mount["camera_serial"] = "other"
        with self.assertRaisesRegex(ValueError, "serial"):
            self.estimate()

    def test_changed_arm_defaults_and_bad_rotation(self):
        self.snap["config_sha256"] = "b" * 64
        with self.assertRaisesRegex(ValueError, "defaults"):
            self.estimate()
        self.snap["config_sha256"] = "a" * 64
        self.mount["R_body_camera"] = np.diag([1, 1, -1]).tolist()
        with self.assertRaisesRegex(ValueError, "rotation"):
            self.estimate()

    def test_invalid_translation_rejected(self):
        for invalid in ([.4, False, .7], [.4, "0", .7], [.4, 0, float("nan")], [.4, 0]):
            with self.subTest(invalid=invalid):
                self.mount["t_body_camera_m"] = invalid
                with self.assertRaises(ValueError):
                    self.estimate()

    def read_fixture(self, root):
        positions = root / ".robot_runtime" / "positions"
        positions.mkdir(parents=True)
        records = {
            positions / "navigation_park.json": self.saved,
            root / "autonomy_envelope.json": self.envelope,
            root / "localization_config.json": self.mount,
        }
        for path, record in records.items():
            path.write_text(json.dumps(record))
        return {p: p.read_bytes() for p in records}

    def platform(self):
        return {"msg": "status", "mode": "MANUAL", "last_cmd": "S",
                "drive_pending": False, "metric_active": False,
                "maintenance_mode": False, "camera_serial": self.serial,
                "motion_epoch": "current-epoch"}

    def test_read_only_bracketed_snapshot(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            originals = self.read_fixture(root)
            out = read_camera_pose(root, root / ".robot_runtime",
                                   lambda: copy.deepcopy(self.snap), self.platform)
            self.assertEqual(out["motion_epoch"], "current-epoch")
            self.assertFalse(out["movement_authorized"])
            self.assertEqual({p: p.read_bytes() for p in originals}, originals)

    def test_readback_rejects_platform_or_arm_change(self):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            self.read_fixture(root)
            states = iter([self.platform(), {**self.platform(), "motion_epoch": "new"}])
            with self.assertRaisesRegex(ValueError, "changed"):
                read_camera_pose(root, root / ".robot_runtime",
                                 lambda: copy.deepcopy(self.snap), lambda: next(states))
            snapshots = iter([self.snap, self.moved()])
            with self.assertRaisesRegex(ValueError, "changed"):
                read_camera_pose(root, root / ".robot_runtime",
                                 lambda: next(snapshots), self.platform)
            with self.assertRaisesRegex(ValueError, "not reporting stopped"):
                read_camera_pose(root, root / ".robot_runtime",
                                 lambda: self.fail("must not poll arm"),
                                 lambda: {**self.platform(), "drive_pending": True})


if __name__ == "__main__":
    unittest.main()
