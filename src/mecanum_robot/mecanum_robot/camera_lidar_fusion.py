"""Laptop-side geometric projection of local 2D LiDAR points into RGB images.

No ROS image topic or extra camera connection is used. Camera time is laptop
HTTP frame receipt time (not exposure time); callers must report that limitation.
"""

from dataclasses import dataclass
import math
from pathlib import Path
from typing import Mapping, Optional, Sequence

import cv2
import numpy as np
import yaml


@dataclass(frozen=True)
class FusionPoint:
    x: float
    y: float
    distance: float


def resolve_calibration_path(config_file: str, configured_path: Optional[str],
                             default_name: str) -> str:
    """Resolve calibration paths relative to the fusion config directory.

    Installed ROS package data lives under ``share/<package>/config``. The
    YAML stores filenames relative to that directory, rather than the package
    share root. Absolute paths remain useful for operator supplied files.
    """
    configured = Path(configured_path or default_name).expanduser()
    if not configured.is_absolute():
        configured = Path(config_file).expanduser().resolve().parent / configured
    return str(configured.resolve())


def load_calibration(path: str):
    """Load only explicitly validated intrinsic/extrinsic YAML files."""
    with Path(path).expanduser().open("r", encoding="utf-8") as stream:
        data = yaml.safe_load(stream) or {}
    if data.get("calibration_valid") is not True:
        raise ValueError("WAITING_CALIBRATION: calibration_valid is not true")
    width, height = int(data["image_width"]), int(data["image_height"])
    K = np.asarray(data["camera_matrix"], dtype=np.float64).reshape((3, 3))
    D = np.asarray(data["distortion_coefficients"], dtype=np.float64).reshape((-1, 1))
    error = float(data["reprojection_error"])
    if width <= 0 or height <= 0 or not np.isfinite(K).all() or K[0, 0] <= 0 or K[1, 1] <= 0:
        raise ValueError("Invalid camera intrinsic calibration")
    if not np.isfinite(D).all() or not math.isfinite(error) or error < 0:
        raise ValueError("Invalid distortion or reprojection error")
    return width, height, K, D, error


def load_extrinsic(path: str) -> tuple[np.ndarray, np.ndarray]:
    """Load the measured mechanical camera pose relative to base_link."""
    with Path(path).expanduser().open("r", encoding="utf-8") as stream:
        data = yaml.safe_load(stream) or {}
    if data.get("calibration_valid") is not True:
        raise ValueError("WAITING_CALIBRATION: camera-LiDAR extrinsic is not validated")
    pose = data.get("camera_pose_base_link") or {}
    if pose.get("parent_frame") != "base_link" or pose.get("child_frame") != "camera_link":
        raise ValueError("Camera pose must define base_link → camera_link")
    xyz = np.asarray(pose.get("xyz_m"), dtype=np.float64).reshape((3,))
    rpy = np.asarray(pose.get("rpy_rad"), dtype=np.float64).reshape((3,))
    if not np.isfinite(xyz).all() or not np.isfinite(rpy).all():
        raise ValueError("Camera pose translation and rotation must be finite")
    return xyz, rpy


def scan_to_laser_points(scan: Mapping) -> np.ndarray:
    """Convert an extracted LaserScan snapshot to Nx3 laser-frame points."""
    ranges = np.asarray(scan["ranges"], dtype=np.float64)
    angles = float(scan["angle_min"]) + np.arange(ranges.size) * float(scan["angle_increment"])
    valid = (
        np.isfinite(ranges)
        & (ranges >= float(scan["range_min"]))
        & (ranges <= float(scan["range_max"]))
        & np.isfinite(angles)
    )
    r = ranges[valid]
    a = angles[valid]
    if r.size == 0:
        return np.empty((0, 3), dtype=np.float64)
    return np.column_stack((r * np.cos(a), r * np.sin(a), np.zeros_like(r)))


def scan_midpoint_stamp(scan: Mapping) -> float:
    """Approximate midpoint from the LaserScan start stamp and time_increment."""
    count = len(scan["ranges"])
    duration = max(0, count - 1) * max(0.0, float(scan["time_increment"]))
    return float(scan["stamp_s"]) + duration * 0.5


def pair_scan_to_frame(frame_received_wall_s: float, scans: Sequence[Mapping],
                       max_difference_s: float, max_scan_age_s: float,
                       now_wall_s: Optional[float] = None):
    """Pick nearest midpoint scan; return (scan, signed delta) or (None, None)."""
    now = float(frame_received_wall_s if now_wall_s is None else now_wall_s)
    usable = [s for s in scans if s.get("frame_id") == "laser"
              and 0.0 <= now - float(s["stamp_s"]) <= max_scan_age_s]
    if not usable:
        return None, None
    scan = min(usable, key=lambda s: abs(scan_midpoint_stamp(s) - frame_received_wall_s))
    delta = frame_received_wall_s - scan_midpoint_stamp(scan)
    if abs(delta) > max_difference_s:
        return None, delta
    return scan, delta


def project_laser_points(points_laser: np.ndarray, T_camera_optical_laser: np.ndarray,
                         camera_matrix: np.ndarray, distortion: np.ndarray,
                         image_width: int, image_height: int) -> list[ FusionPoint ]:
    """Transform laser points to optical coordinates and project with distortion."""
    points = np.asarray(points_laser, dtype=np.float64).reshape((-1, 3))
    transform = np.asarray(T_camera_optical_laser, dtype=np.float64)
    K = np.asarray(camera_matrix, dtype=np.float64).reshape((3, 3))
    D = np.asarray(distortion, dtype=np.float64).reshape((-1, 1))
    if transform.shape != (4, 4) or not np.isfinite(transform).all():
        raise ValueError("Extrinsic transform must be a finite 4x4 matrix")
    if not np.isfinite(K).all() or K[0, 0] <= 0 or K[1, 1] <= 0:
        raise ValueError("Camera intrinsics are invalid")
    optical = (transform[:3, :3] @ points.T + transform[:3, 3:4]).T
    front = np.isfinite(optical).all(axis=1) & (optical[:, 2] > 0.0)
    optical = optical[front]
    original = points[front]
    if optical.size == 0:
        return []
    pixels, _ = cv2.projectPoints(optical.reshape((-1, 1, 3)), np.zeros(3), np.zeros(3), K, D)
    pixels = pixels.reshape((-1, 2))
    inside = (np.isfinite(pixels).all(axis=1) & (pixels[:, 0] >= 0)
              & (pixels[:, 0] < int(image_width)) & (pixels[:, 1] >= 0)
              & (pixels[:, 1] < int(image_height)))
    return [FusionPoint(float(u), float(v), float(math.hypot(p[0], p[1])))
            for (u, v), p in zip(pixels[inside], original[inside])]


def overlay_dots(points: Sequence[FusionPoint], distance_min: float = 0.2,
                 distance_max: float = 4.0) -> list[tuple[float, float, tuple[int, int, int]]]:
    """Chấm (x, y, màu RGB) theo khoảng cách — cùng thang màu với ``make_overlay``.

    Dashboard vẽ các chấm này lên MỖI khung camera mới (QPainter) thay vì hiển thị ảnh overlay 5 Hz đã cũ
    ⇒ video không giật/nhấp nháy khi bật điểm LiDAR.
    """
    lo, hi = float(distance_min), float(distance_max)
    if not (math.isfinite(lo) and math.isfinite(hi) and hi > lo):
        raise ValueError("Invalid distance color range")
    dots = []
    for point in points:
        t = min(1.0, max(0.0, (point.distance - lo) / (hi - lo)))
        dots.append((float(point.x), float(point.y), (int(255 * (1.0 - t)), int(255 * t), 32)))
    return dots


def make_overlay(rgb_image: np.ndarray, points: Sequence[FusionPoint],
                 distance_min: float = 0.2, distance_max: float = 4.0) -> np.ndarray:
    """Return a fresh RGB overlay; input frame is never modified."""
    overlay = np.asarray(rgb_image).copy()
    if overlay.ndim != 3 or overlay.shape[2] != 3:
        raise ValueError("Expected an RGB image")
    lo, hi = float(distance_min), float(distance_max)
    if not (math.isfinite(lo) and math.isfinite(hi) and hi > lo):
        raise ValueError("Invalid distance color range")
    for point in points:
        t = min(1.0, max(0.0, (point.distance - lo) / (hi - lo)))
        color = (int(255 * (1.0 - t)), int(255 * t), 32)
        cv2.circle(overlay, (round(point.x), round(point.y)), 3, color, -1, cv2.LINE_AA)
    return overlay
