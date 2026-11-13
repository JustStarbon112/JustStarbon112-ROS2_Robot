"""Tests for the checkerboard-free camera <-> LiDAR calibration (ADR-013)."""

import math
import os
import tempfile
import unittest
from pathlib import Path
from unittest import mock

import cv2
import numpy as np

from mecanum_robot import camera_lidar_autocal as cal
from mecanum_robot.camera_lidar_fusion import load_calibration, load_extrinsic

W, H = 640, 480
# cx is fixed at the image centre by design (inseparable from yaw).
TRUE = dict(focal=673.0, cx=320.0, ty=0.035, yaw=math.radians(2.0), tx=0.052, tz=0.0, pitch=0.0)


def synthetic_observation(x_face, y_centre, width_m=0.40, noise_px=0.0, rng=None):
    y_left, y_right = y_centre + width_m / 2.0, y_centre - width_m / 2.0
    pts = np.array([[x_face, y_left, 0.0], [x_face, y_right, 0.0], [x_face, y_centre, 0.0]])
    u = cal.project_columns(pts, TRUE["focal"], TRUE["cx"], TRUE["tx"], TRUE["ty"],
                            TRUE["tz"], TRUE["pitch"], TRUE["yaw"])
    if noise_px and rng is not None:
        u = u + rng.normal(0.0, noise_px, size=3)
    return cal.PoseObservation(x_face, y_left, y_right, float(u[0]), float(u[1]), float(u[2]), W, H, 40)


def three_poses(noise_px=0.0):
    rng = np.random.default_rng(7)
    # Near / middle / far, target fully inside the 640 px frame.
    return [synthetic_observation(0.60, 0.12, width_m=0.25, noise_px=noise_px, rng=rng),
            synthetic_observation(0.90, 0.00, width_m=0.30, noise_px=noise_px, rng=rng),
            synthetic_observation(1.30, -0.15, width_m=0.40, noise_px=noise_px, rng=rng)]


def synthetic_scan(x_face, y_left, y_right, wall=3.0, raw=False):
    """360-ray scan: flat target in front, distant wall elsewhere."""
    n = 720
    inc = 2.0 * math.pi / n
    angles = -math.pi + np.arange(n) * inc            # robot-frame bearings
    ranges = np.full(n, wall)
    for i, a in enumerate(angles):
        if abs(a) < math.radians(45):
            y = x_face * math.tan(a)
            if y_right <= y <= y_left:
                ranges[i] = x_face / math.cos(a)
    if raw:  # C1M1 driver order: 0 rad = robot rear
        ranges = np.roll(ranges, n // 2)
    return {"ranges": ranges.tolist(), "angle_min": -math.pi, "angle_increment": inc,
            "range_min": 0.05, "range_max": 12.0, "frame_id": "laser"}


class SolverTest(unittest.TestCase):
    def test_three_poses_at_different_depths_recover_focal_offset_and_yaw(self):
        result = cal.solve(three_poses(), tx=TRUE["tx"])
        self.assertTrue(result.ty_estimated)
        self.assertTrue(result.valid, result.reasons)
        self.assertAlmostEqual(result.focal_px, TRUE["focal"], delta=0.5)
        self.assertEqual(result.cx, W / 2.0)
        self.assertAlmostEqual(result.ty, TRUE["ty"], delta=1e-3)
        self.assertAlmostEqual(result.yaw, TRUE["yaw"], delta=1e-3)
        self.assertLess(result.residual_rms_px, 0.05)

    def test_noisy_detections_still_within_tolerance(self):
        result = cal.solve(three_poses(noise_px=1.0), tx=TRUE["tx"])
        self.assertTrue(result.valid, result.reasons)
        self.assertAlmostEqual(result.focal_px, TRUE["focal"], delta=25.0)
        self.assertAlmostEqual(result.ty, TRUE["ty"], delta=0.03)

    def test_single_pose_keeps_offset_prior_and_says_so(self):
        result = cal.solve([three_poses()[1]], tx=TRUE["tx"], ty_prior=TRUE["ty"])
        self.assertFalse(result.ty_estimated)
        self.assertEqual(result.ty, TRUE["ty"])
        self.assertAlmostEqual(result.focal_px, TRUE["focal"], delta=0.5)
        self.assertAlmostEqual(result.yaw, TRUE["yaw"], delta=1e-3)
        self.assertTrue(result.valid)
        self.assertTrue(any("Chỉ 1 tư thế" in r for r in result.reasons))

    def test_poses_at_same_depth_do_not_estimate_offset(self):
        rng = np.random.default_rng(1)
        poses = [synthetic_observation(0.9, 0.15, rng=rng), synthetic_observation(0.9, -0.10, rng=rng)]
        result = cal.solve(poses, tx=TRUE["tx"], ty_prior=TRUE["ty"])
        self.assertFalse(result.ty_estimated)
        self.assertTrue(any("chênh khoảng cách" in r for r in result.reasons))

    def test_inconsistent_columns_are_rejected(self):
        poses = three_poses()
        bad = poses[2]
        poses[2] = cal.PoseObservation(bad.x_face, bad.y_left, bad.y_right, bad.u_left + 60.0,
                                       bad.u_right - 45.0, bad.u_center + 30.0, W, H)
        result = cal.solve(poses, tx=TRUE["tx"])
        self.assertFalse(result.valid)

    def test_mixed_resolutions_raise(self):
        poses = three_poses()
        poses[0] = cal.PoseObservation(0.8, 0.5, 0.1, 10, 100, 55, 1280, 720)
        with self.assertRaises(cal.CalibrationError):
            cal.solve(poses)


class LidarAndImageTest(unittest.TestCase):
    def test_front_face_from_local_and_raw_scans(self):
        for raw in (False, True):
            scan = synthetic_scan(0.80, 0.25, -0.15, raw=raw)
            points, angles = cal.scan_points_robot_frame(scan, raw_c1_angles=raw)
            face = cal.find_front_face(points, angles)
            self.assertAlmostEqual(face.x_face, 0.80, delta=0.005)
            # sub-beam edge refinement: well inside one 0.5 deg step (7 mm here)
            self.assertAlmostEqual(face.left[1], 0.25, delta=0.004)
            self.assertAlmostEqual(face.right[1], -0.15, delta=0.004)
            self.assertGreater(face.points, 20)

    def test_empty_front_raises(self):
        scan = synthetic_scan(0.80, -5.0, -6.0)  # no target
        points, angles = cal.scan_points_robot_frame(scan, raw_c1_angles=False)
        with self.assertRaises(cal.CalibrationError):
            cal.find_front_face(points, angles)

    def test_auto_detect_bright_target(self):
        image = np.full((H, W, 3), 60, np.uint8)
        cv2.rectangle(image, (180, 150), (430, 330), (235, 235, 235), -1)
        u_left, u_right, u_center = cal.auto_detect_columns(image)
        self.assertAlmostEqual(u_left, 180, delta=3)
        self.assertAlmostEqual(u_right, 431, delta=3)
        self.assertAlmostEqual(u_center, 305.5, delta=3)

    def test_auto_detect_prefers_blob_matching_lidar_prediction(self):
        image = np.full((H, W, 3), 50, np.uint8)
        cv2.rectangle(image, (20, 100), (200, 400), (240, 240, 240), -1)    # larger distractor
        cv2.rectangle(image, (400, 200), (520, 300), (230, 230, 230), -1)   # real target
        u_left, u_right, _ = cal.auto_detect_columns(image, expected_u=(395, 525))
        self.assertAlmostEqual(u_left, 400, delta=3)
        self.assertAlmostEqual(u_right, 521, delta=3)


    def test_target_clipped_by_image_border_is_rejected(self):
        scan = synthetic_scan(0.80, 0.30, -0.10)
        image = np.full((H, W, 3), 50, np.uint8)
        cv2.rectangle(image, (0, 150), (250, 330), (235, 235, 235), -1)   # touches left border
        with self.assertRaises(cal.CalibrationError):
            cal.make_observation(scan, image, raw_c1_angles=False)

    def test_observation_end_to_end_from_scan_and_image(self):
        y_left, y_right, x_face = 0.24, -0.06, 0.85
        scan = synthetic_scan(x_face, y_left, y_right)
        u = cal.project_columns(np.array([[x_face, y_left, 0.0], [x_face, y_right, 0.0]]),
                                TRUE["focal"], TRUE["cx"], TRUE["tx"], TRUE["ty"], 0.0, 0.0, TRUE["yaw"])
        image = np.full((H, W, 3), 50, np.uint8)
        cv2.rectangle(image, (int(round(u[0])), 160), (int(round(u[1])), 320), (235, 235, 235), -1)
        obs = cal.make_observation(scan, image, raw_c1_angles=False)
        self.assertAlmostEqual(obs.x_face, x_face, delta=0.01)
        self.assertAlmostEqual(obs.u_left, u[0], delta=2.0)
        self.assertAlmostEqual(obs.u_right, u[1], delta=2.0)


class StorageAndGeometryTest(unittest.TestCase):
    def test_written_files_load_with_fusion_loaders(self):
        result = cal.solve(three_poses(), tx=TRUE["tx"]).with_vertical(0.01, math.radians(-1.0))
        with tempfile.TemporaryDirectory() as tmp:
            intr, extr = cal.write_calibration(result, Path(tmp))
            width, height, K, D, err = load_calibration(str(intr))
            xyz, rpy = load_extrinsic(str(extr))
        self.assertEqual((width, height), (W, H))
        self.assertAlmostEqual(K[0, 0], TRUE["focal"], delta=0.5)
        self.assertEqual(K[0, 2], W / 2.0)
        self.assertAlmostEqual(xyz[0], cal.DEFAULT_LASER_IN_BASE_XYZ[0] + TRUE["tx"], delta=1e-3)
        self.assertAlmostEqual(xyz[1], TRUE["ty"], delta=1e-3)
        self.assertAlmostEqual(xyz[2], cal.DEFAULT_LASER_IN_BASE_XYZ[2] + 0.01, delta=1e-3)
        self.assertAlmostEqual(rpy[1], math.radians(-1.0), delta=1e-4)
        self.assertGreaterEqual(err, 0.0)

    def test_invalid_result_is_written_as_not_valid(self):
        poses = three_poses()
        bad = poses[0]
        poses[0] = cal.PoseObservation(bad.x_face, bad.y_left, bad.y_right, bad.u_left - 80,
                                       bad.u_right + 70, bad.u_center, W, H)
        result = cal.solve(poses)
        self.assertFalse(result.valid)
        with tempfile.TemporaryDirectory() as tmp:
            intr, _ = cal.write_calibration(result, Path(tmp))
            with self.assertRaises(ValueError):
                load_calibration(str(intr))

    def test_optical_transform_matches_column_model(self):
        result = cal.solve(three_poses(), tx=TRUE["tx"])
        xyz, rpy = cal.camera_pose_in_base(result)
        T = cal.optical_from_laser(xyz, rpy)
        point = np.array([0.9, -0.2, 0.0])
        optical = T[:3, :3] @ point + T[:3, 3]
        u_tf = result.focal_px * optical[0] / optical[2] + result.cx
        u_model = cal.project_columns(point[None, :], result.focal_px, result.cx, result.tx,
                                      result.ty, result.tz, result.pitch, result.yaw)[0]
        self.assertAlmostEqual(u_tf, u_model, delta=1e-6)
        # laser +X goes to optical +Z (camera looks forward)
        self.assertGreater(optical[2], 0.5)

    def test_preferred_path_uses_user_config_when_present(self):
        with tempfile.TemporaryDirectory() as tmp:
            packaged = Path(tmp) / "share" / cal.INTRINSICS_FILENAME
            packaged.parent.mkdir()
            packaged.write_text("x", encoding="utf-8")
            with mock.patch.dict(os.environ, {"XDG_CONFIG_HOME": str(Path(tmp) / "cfg")}):
                self.assertEqual(cal.preferred_calibration_path(str(packaged)), str(packaged))
                user = cal.user_calibration_dir() / cal.INTRINSICS_FILENAME
                user.parent.mkdir(parents=True)
                user.write_text("y", encoding="utf-8")
                self.assertEqual(cal.preferred_calibration_path(str(packaged)), str(user))


if __name__ == "__main__":
    unittest.main()
