import math
from pathlib import Path
import tempfile
import unittest

import numpy as np

from mecanum_robot.camera_lidar_fusion import (
    FusionPoint,
    make_overlay,
    pair_scan_to_frame,
    project_laser_points,
    scan_midpoint_stamp,
    scan_to_laser_points,
    load_calibration,
    load_extrinsic,
    resolve_calibration_path,
)
from mecanum_robot.http_mjpeg_camera import HttpMjpegCamera
from PyQt5.QtGui import QImage


def make_scan(ranges=(1.0, float("nan"), float("inf"), 0.05, 8.0), stamp=10.0):
    return {
        "frame_id": "laser", "stamp_s": stamp, "angle_min": 0.0,
        "angle_increment": math.pi / 2, "time_increment": 0.01,
        "scan_time": 0.1, "range_min": 0.1, "range_max": 8.0,
        "ranges": tuple(ranges),
    }


class CameraLidarFusionTest(unittest.TestCase):
    def test_scan_polar_cartesian_filters_invalid_ranges(self):
        points = scan_to_laser_points(make_scan())
        self.assertEqual(points.shape, (2, 3))
        np.testing.assert_allclose(points[0], [1.0, 0.0, 0.0])
        np.testing.assert_allclose(points[1], [8.0, 0.0, 0.0], atol=1e-8)


    def test_scan_midpoint_and_timestamp_pairing(self):
        scan = make_scan((1.0, 1.0, 1.0), stamp=10.0)
        self.assertAlmostEqual(scan_midpoint_stamp(scan), 10.01)
        selected, delta = pair_scan_to_frame(10.02, [scan], 0.05, 0.5)
        self.assertIs(selected, scan)
        self.assertAlmostEqual(delta, 0.01)
        self.assertIsNone(pair_scan_to_frame(10.5, [scan], 0.05, 1.0)[0])


    def test_projection_uses_optical_convention_and_drops_behind_and_outside(self):
        # laser +X (forward) -> optical +Z; laser +Y (left) -> optical -X.
        transform = np.array([[0, -1, 0, 0], [0, 0, -1, 0], [1, 0, 0, 0], [0, 0, 0, 1]], dtype=float)
        K = np.array([[100, 0, 50], [0, 100, 40], [0, 0, 1]], dtype=float)
        points = np.array([[1, 0, 0], [-1, 0, 0], [1, -2, 0]], dtype=float)
        projected = project_laser_points(points, transform, K, np.zeros(5), 100, 80)
        self.assertEqual(len(projected), 1)
        self.assertEqual((projected[0].x, projected[0].y), (50.0, 40.0))
        self.assertEqual(projected[0].distance, 1.0)


    def test_overlay_copies_rgb_image_and_colors_projected_points(self):
        image = np.zeros((80, 100, 3), dtype=np.uint8)
        original = image.copy()
        result = make_overlay(image, [FusionPoint(50, 40, 1.0)])
        np.testing.assert_array_equal(image, original)
        self.assertTrue(np.any(result != image))

    def test_distortion_is_applied_during_projection(self):
        transform = np.array([[0, -1, 0, 0], [0, 0, -1, 0], [1, 0, 0, 0], [0, 0, 0, 1]], dtype=float)
        K = np.array([[100, 0, 50], [0, 100, 40], [0, 0, 1]], dtype=float)
        point = np.array([[1, 0.2, 0]], dtype=float)
        undistorted = project_laser_points(point, transform, K, np.zeros(5), 100, 80)[0]
        distorted = project_laser_points(point, transform, K, np.array([1, 0, 0, 0, 0]), 100, 80)[0]
        self.assertNotAlmostEqual(undistorted.x, distorted.x, places=3)

    def test_camera_mailbox_snapshot_does_not_consume_dashboard_frame(self):
        camera = HttpMjpegCamera("http://127.0.0.1:8080/stream")
        frame = QImage(8, 6, QImage.Format_RGB888)
        with camera._frame_lock:
            camera._latest_frame = frame
            camera._shared_latest_frame = frame
            camera._frame_sequence = 7
            camera._frame_received_wall_s = 100.0
            camera._frame_received_monotonic = 50.0
        first = camera.latest_frame_snapshot()
        second = camera.latest_frame_snapshot()
        self.assertEqual(first[1:], (7, 100.0, 50.0))
        self.assertEqual(second[1:], (7, 100.0, 50.0))
        self.assertIsNot(first[0], second[0])
        self.assertIsNotNone(camera.take_latest_frame())
        self.assertIsNotNone(camera.latest_frame_snapshot())


    def test_calibration_files_fail_closed_when_not_physically_validated(self):
        with tempfile.TemporaryDirectory() as directory:
            intrinsic = Path(directory) / "intrinsics.yaml"
            intrinsic.write_text("calibration_valid: false\n", encoding="utf-8")
            extrinsic = Path(directory) / "extrinsics.yaml"
            extrinsic.write_text("calibration_valid: false\n", encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "WAITING_CALIBRATION"):
                load_calibration(str(intrinsic))
            with self.assertRaisesRegex(ValueError, "WAITING_CALIBRATION"):
                load_extrinsic(str(extrinsic))

    def test_relative_calibration_paths_resolve_beside_fusion_config(self):
        with tempfile.TemporaryDirectory() as directory:
            config_dir = Path(directory) / "config"
            config_dir.mkdir()
            config_file = config_dir / "camera_lidar_fusion.yaml"
            self.assertEqual(
                resolve_calibration_path(str(config_file), "camera_intrinsics.yaml", "fallback.yaml"),
                str((config_dir / "camera_intrinsics.yaml").resolve()),
            )
            absolute = config_dir / "custom.yaml"
            self.assertEqual(
                resolve_calibration_path(str(config_file), str(absolute), "fallback.yaml"),
                str(absolute.resolve()),
            )


if __name__ == "__main__":
    unittest.main()
