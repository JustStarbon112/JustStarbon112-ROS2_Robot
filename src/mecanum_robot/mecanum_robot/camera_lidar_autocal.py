"""Target-based camera <-> 2D LiDAR calibration without a checkerboard.

Method (ADR-013)
----------------
A 2D LiDAR measures the true metric position of any vertical flat surface it
sees.  Place ONE flat, light-coloured target (cardboard box, A3 sheet on a
board, cupboard door...) in front of the robot.  For each capture ("pose"):

* the LiDAR gives the target face depth and its left/right edges, and
* the camera image gives the same target's left/right/centre columns,

so every pose yields two 3D-edge <-> image-column correspondences.

Observability (why three poses at DIFFERENT distances):
``u = cx - f*(y - ty)/x - f*yaw`` (to first order).  ``cx`` and ``yaw`` shift
the whole image identically, so ``cx`` is fixed at the image centre and
``yaw`` absorbs both.  ``ty`` scales with ``1/x`` and is only separable from
``yaw`` when targets are captured at different depths; a single pose (the
ADR-011 method of 2026-11-12) cannot tell them apart.  With three poses at
roughly 0.6 / 0.9 / 1.3 m the 6 equations over-determine (f, yaw, ty) and the
RMS reprojection residual becomes a genuine self-check gating
``calibration_valid``.

LiDAR edges are refined to sub-beam accuracy: the true edge lies between the
last ray hitting the target and the first ray missing it, so the edge ray is
taken half an angular step outwards and intersected with a line fitted
through the target face (which also handles a slightly slanted target).

A 2D scan plane cannot observe the camera height ``z`` or ``pitch``; those
stay explicit priors that the dashboard refines interactively with a live
overlay (the LiDAR dots must sit on the target face).

Everything here is pure numpy/OpenCV so it can be unit tested without ROS.
Laser-frame convention: X towards the robot nose, Y left, Z up (urdf
``laser_joint``).  ``/scan/local`` already uses it; raw ``/scan_full`` angles
from the C1M1 driver are rotated by 180 degrees (``align_scan_to_robot_frame``).
"""

from __future__ import annotations

from dataclasses import dataclass, field
import math
import os
from pathlib import Path
from typing import Mapping, Optional, Sequence

import cv2
import numpy as np

# base_link -> laser (urdf/mecanum_robot.urdf.xacro, laser_joint). Used only
# when the live TF is unavailable (offline CLI use).
DEFAULT_LASER_IN_BASE_XYZ = (0.1028, 0.0, 0.185)  # scan plane, measured 2026-11-15 (ADR-018)
# camera_link origin in the laser frame along X (CAD 0.155 - laser 0.1028).
DEFAULT_CAMERA_TX_IN_LASER = 0.052

# REP-103 camera_link (X fwd, Y left, Z up) -> optical (X right, Y down, Z fwd).
R_LINK_TO_OPTICAL = np.array([[0.0, -1.0, 0.0],
                              [0.0, 0.0, -1.0],
                              [1.0, 0.0, 0.0]])

INTRINSICS_FILENAME = "camera_intrinsics.yaml"
EXTRINSICS_FILENAME = "camera_lidar_extrinsics.yaml"

# Acceptance thresholds for an over-determined (>= 2 pose) solution.
MAX_RMS_RESIDUAL_PX = 3.0
MAX_ABS_RESIDUAL_PX = 8.0
MIN_HFOV_DEG = 30.0
MAX_HFOV_DEG = 120.0
MIN_TARGET_WIDTH_M = 0.10
MIN_DEPTH_SPREAD_M = 0.25          # poses must differ in distance to observe ty
RECOMMENDED_POSES = 3


class CalibrationError(ValueError):
    """Raised when a capture cannot produce a usable observation."""


@dataclass(frozen=True)
class PoseObservation:
    """One capture: LiDAR target geometry (laser frame) + image columns."""

    x_face: float
    y_left: float
    y_right: float
    u_left: float
    u_right: float
    u_center: float
    image_width: int
    image_height: int
    lidar_points: int = 0
    x_left: Optional[float] = None    # edge depths when the target is slanted
    x_right: Optional[float] = None
    use_center: bool = False          # True only for an independently measured u_center

    @property
    def left_point(self) -> np.ndarray:
        return np.array([self.x_face if self.x_left is None else self.x_left, self.y_left, 0.0])

    @property
    def right_point(self) -> np.ndarray:
        return np.array([self.x_face if self.x_right is None else self.x_right, self.y_right, 0.0])

    @property
    def target_width_m(self) -> float:
        return float(np.linalg.norm(self.left_point - self.right_point))

    def correspondences(self) -> list[tuple[np.ndarray, float]]:
        pairs = [(self.left_point, self.u_left), (self.right_point, self.u_right)]
        if self.use_center:
            pairs.append((0.5 * (self.left_point + self.right_point), self.u_center))
        return pairs


@dataclass
class CalibrationResult:
    focal_px: float
    cx: float
    cy: float
    ty: float
    yaw: float
    tx: float
    tz: float
    pitch: float
    image_width: int
    image_height: int
    poses: int
    residual_rms_px: float
    residual_max_px: float
    ty_estimated: bool
    valid: bool
    reasons: list[str] = field(default_factory=list)

    @property
    def hfov_deg(self) -> float:
        return 2.0 * math.degrees(math.atan(0.5 * self.image_width / self.focal_px))

    def camera_matrix(self) -> list[list[float]]:
        return [[self.focal_px, 0.0, self.cx], [0.0, self.focal_px, self.cy], [0.0, 0.0, 1.0]]

    def with_vertical(self, tz: float, pitch: float) -> "CalibrationResult":
        """Return a copy with operator-refined camera height/pitch."""
        copy = CalibrationResult(**{k: getattr(self, k) for k in self.__dataclass_fields__})
        copy.reasons = list(self.reasons)
        copy.tz, copy.pitch = float(tz), float(pitch)
        return copy


# --------------------------------------------------------------------------- geometry

def rpy_to_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


def matrix_to_rpy(rotation: np.ndarray) -> tuple[float, float, float]:
    r = np.asarray(rotation, dtype=np.float64)
    pitch = math.asin(max(-1.0, min(1.0, -r[2, 0])))
    if abs(math.cos(pitch)) > 1e-9:
        roll = math.atan2(r[2, 1], r[2, 2])
        yaw = math.atan2(r[1, 0], r[0, 0])
    else:  # gimbal lock; never expected for a forward camera
        roll = 0.0
        yaw = math.atan2(-r[0, 1], r[1, 1])
    return roll, pitch, yaw


def pose_matrix(xyz: Sequence[float], rpy: Sequence[float]) -> np.ndarray:
    matrix = np.eye(4)
    matrix[:3, :3] = rpy_to_matrix(*[float(v) for v in rpy])
    matrix[:3, 3] = [float(v) for v in xyz]
    return matrix


def default_laser_in_base() -> np.ndarray:
    return pose_matrix(DEFAULT_LASER_IN_BASE_XYZ, (0.0, 0.0, 0.0))


def camera_pose_in_base(result: CalibrationResult,
                        laser_in_base: Optional[np.ndarray] = None) -> tuple[list[float], list[float]]:
    """camera_link pose in base_link (xyz metres, rpy radians)."""
    t_base_laser = default_laser_in_base() if laser_in_base is None else np.asarray(laser_in_base)
    t_laser_cam = pose_matrix((result.tx, result.ty, result.tz), (0.0, result.pitch, result.yaw))
    t_base_cam = t_base_laser @ t_laser_cam
    return [float(v) for v in t_base_cam[:3, 3]], [float(v) for v in matrix_to_rpy(t_base_cam[:3, :3])]


def optical_from_laser(camera_xyz_base: Sequence[float], camera_rpy_base: Sequence[float],
                       laser_in_base: Optional[np.ndarray] = None) -> np.ndarray:
    """4x4 transform mapping laser-frame points into camera_optical_frame.

    Equivalent to the TF lookup ``camera_optical_frame <- laser`` but built
    directly from the extrinsic YAML, so the overlay needs neither the optional
    ``camera_tf`` URDF frames nor an app restart after re-calibration.
    """
    t_base_laser = default_laser_in_base() if laser_in_base is None else np.asarray(laser_in_base)
    t_base_cam = pose_matrix(camera_xyz_base, camera_rpy_base)
    t_opt_cam = np.eye(4)
    t_opt_cam[:3, :3] = R_LINK_TO_OPTICAL
    return t_opt_cam @ np.linalg.inv(t_base_cam) @ t_base_laser


def project_columns(points_laser: np.ndarray, focal: float, cx: float, tx: float, ty: float,
                    tz: float, pitch: float, yaw: float) -> np.ndarray:
    """Image column u of laser-frame points for a camera at (tx,ty,tz) in the laser frame."""
    rotation = rpy_to_matrix(0.0, pitch, yaw)
    rel = (rotation.T @ (np.asarray(points_laser, dtype=np.float64) - np.array([tx, ty, tz])).T)
    optical = R_LINK_TO_OPTICAL @ rel
    return focal * optical[0] / optical[2] + cx


# --------------------------------------------------------------------------- LiDAR side

def scan_points_robot_frame(scan: Mapping, raw_c1_angles: Optional[bool] = None
                            ) -> tuple[np.ndarray, np.ndarray]:
    """LaserScan snapshot -> (Nx3 laser-frame points, angles) sorted by angle.

    ``raw_c1_angles`` True for ``/scan_full`` (driver angles, 0 = robot rear),
    False for ``/scan/local``.  ``None`` keeps the historical heuristic
    (frame ``laser`` with ``angle_min`` ~ -pi means raw driver output).
    """
    ranges = np.asarray(scan["ranges"], dtype=np.float64)
    angle_min = float(scan["angle_min"])
    angles = angle_min + np.arange(ranges.size) * float(scan["angle_increment"])
    if raw_c1_angles is None:
        raw_c1_angles = scan.get("frame_id", "laser") == "laser" and angle_min <= -math.pi + 1e-3
    if raw_c1_angles:
        angles = angles - math.pi
    angles = (angles + math.pi) % (2.0 * math.pi) - math.pi
    rmin = float(scan.get("range_min", 0.05))
    rmax = float(scan.get("range_max", 12.0))
    valid = np.isfinite(ranges) & (ranges >= max(rmin, 0.10)) & (ranges <= min(rmax, 8.0))
    r, a = ranges[valid], angles[valid]
    order = np.argsort(a)
    r, a = r[order], a[order]
    return np.column_stack((r * np.cos(a), r * np.sin(a), np.zeros_like(r))), a


@dataclass(frozen=True)
class FaceEdges:
    x_face: float
    left: tuple[float, float]
    right: tuple[float, float]
    points: int


def _ray_line_intersection(angle: float, centre: np.ndarray, direction: np.ndarray) -> Optional[np.ndarray]:
    ray = np.array([math.cos(angle), math.sin(angle)])
    matrix = np.column_stack((ray, -direction))
    if abs(np.linalg.det(matrix)) < 1e-6:
        return None
    t, _ = np.linalg.solve(matrix, centre)
    return t * ray if t > 0 else None


def find_front_face(points: np.ndarray, angles: np.ndarray, half_angle_deg: float = 32.0,
                    min_range: float = 0.30, max_range: float = 2.5) -> FaceEdges:
    """Closest flat target ahead with sub-beam refined left/right edges."""
    deg = np.degrees(angles)
    radius = np.hypot(points[:, 0], points[:, 1])
    near = (np.abs(deg) <= half_angle_deg) & (radius >= min_range) & (radius <= max_range)
    if near.sum() < 8:
        raise CalibrationError(
            f"LiDAR không thấy vật nào trước xe (±{half_angle_deg:.0f}°, {min_range:.1f}–{max_range:.1f} m)")
    idx = np.where(near)[0]
    # Split on angular gaps and on range jumps: a target at 0.8 m in front of a
    # wall at 1.5 m is one angular run but two depth runs.
    runs, current = [], [idx[0]]
    for prev, cur in zip(idx, idx[1:]):
        if cur == prev + 1 and abs(radius[cur] - radius[prev]) < 0.15:
            current.append(cur)
        else:
            runs.append(current)
            current = [cur]
    runs.append(current)
    candidates = [run for run in runs if len(run) >= 6]
    if not candidates:
        raise CalibrationError("Không tách được một mặt phẳng liền trước xe")
    run = min(candidates, key=lambda r: float(np.median(radius[r])))
    sel = points[run][:, :2]
    step = float(np.median(np.diff(angles))) if angles.size > 1 else 0.0
    centre = sel.mean(axis=0)
    _, _, vt = np.linalg.svd(sel - centre)
    direction = vt[0]
    edges = []
    for index, outward in ((run[-1], +0.5 * step), (run[0], -0.5 * step)):   # left, right
        hit = _ray_line_intersection(float(angles[index]) + outward, centre, direction)
        edges.append(tuple(hit) if hit is not None else tuple(points[index][:2]))
    left, right = edges
    return FaceEdges(float(np.median(sel[:, 0])), (float(left[0]), float(left[1])),
                     (float(right[0]), float(right[1])), len(run))


# --------------------------------------------------------------------------- image side

def auto_detect_columns(bgr_image: np.ndarray, expected_u: Optional[tuple[float, float]] = None,
                        band_rows: Optional[tuple[int, int]] = None) -> tuple[float, float, float]:
    """(u_left, u_right, u_center) of the bright target blob.

    Otsu thresholding adapts to the room lighting.  ``band_rows`` restricts the
    search to the rows around where the LiDAR scan plane projects, so a bright
    wall or ceiling above/below the target cannot merge with it.  When
    ``expected_u`` (columns predicted from the LiDAR edges and the current
    calibration) is given, the blob overlapping that span best wins;
    otherwise the largest wide blob does.
    """
    image = np.asarray(bgr_image)
    if image.ndim != 3:
        raise CalibrationError("Cần ảnh màu BGR")
    gray = cv2.GaussianBlur(cv2.cvtColor(image, cv2.COLOR_BGR2GRAY), (5, 5), 0)
    if band_rows is not None:
        top = max(0, int(band_rows[0]))
        bottom = min(gray.shape[0], int(band_rows[1]))
        if bottom - top >= 10:
            gray = gray[top:bottom]
    _, mask = cv2.threshold(gray, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    height, width = gray.shape
    best, best_score = None, -1.0
    for contour in contours:
        x, y, w, h = cv2.boundingRect(contour)
        area = cv2.contourArea(contour)
        if area < 0.004 * width * height or w < 20:
            continue
        if x <= 1 and x + w >= width - 1:      # spans the whole frame: background/wall
            continue
        if expected_u is not None:
            lo, hi = sorted(expected_u)
            overlap = max(0.0, min(hi, x + w) - max(lo, x))
            union = max(hi, x + w) - min(lo, x)
            score = overlap / max(1.0, union)
        else:
            score = area
        if score > best_score:
            best, best_score = (x, w), score
    if best is None or (expected_u is not None and best_score < 0.25):
        raise CalibrationError(
            "Không tự nhận ra vật hiệu chuẩn trong ảnh; dùng vật sáng màu trên nền tối hơn")
    x, w = best
    return float(x), float(x + w), float(x) + 0.5 * float(w)


def predict_columns(x_face: float, y_left: float, y_right: float, camera_matrix: np.ndarray,
                    camera_xyz_base: Sequence[float], camera_rpy_base: Sequence[float],
                    laser_in_base: Optional[np.ndarray] = None) -> tuple[float, float, float]:
    """(u_left, u_right, v_row) where the current calibration expects the target edges."""
    transform = optical_from_laser(camera_xyz_base, camera_rpy_base, laser_in_base)
    pts = np.array([[x_face, y_left, 0.0], [x_face, y_right, 0.0]])
    optical = (transform[:3, :3] @ pts.T + transform[:3, 3:4]).T
    K = np.asarray(camera_matrix, dtype=np.float64).reshape((3, 3))
    u = K[0, 0] * optical[:, 0] / optical[:, 2] + K[0, 2]
    v = K[1, 1] * optical[:, 1] / optical[:, 2] + K[1, 2]
    return float(u[0]), float(u[1]), float(np.mean(v))


def make_observation(scan: Mapping, bgr_image: np.ndarray, raw_c1_angles: Optional[bool] = None,
                     columns: Optional[tuple[float, float, Optional[float]]] = None,
                     predict=None) -> PoseObservation:
    """Build one pose.  ``predict(x_face, y_left, y_right) -> (u_left, u_right, v_row)``
    (optional, from the current calibration) steers the image detector towards
    the LiDAR-measured target: search band around ``v_row``, prefer the blob
    overlapping ``u_left..u_right``."""
    points, angles = scan_points_robot_frame(scan, raw_c1_angles)
    face = find_front_face(points, angles)
    x_face, (x_left, y_left), (x_right, y_right) = face.x_face, face.left, face.right
    width_m = math.hypot(x_left - x_right, y_left - y_right)
    if width_m < MIN_TARGET_WIDTH_M:
        raise CalibrationError(
            f"Vật quá hẹp ({width_m * 100:.0f} cm); dùng vật rộng ≥ {MIN_TARGET_WIDTH_M * 100:.0f} cm")
    use_center = False
    if columns is None or columns[0] is None or columns[1] is None:
        expected_u, band = None, None
        if predict is not None:
            try:
                pu_left, pu_right, v_row = predict(x_face, y_left, y_right)
                expected_u = (pu_left, pu_right)
                half = 0.12 * np.asarray(bgr_image).shape[0]       # ~±58 px at 480 p
                band = (int(v_row - half), int(v_row + half))
            except Exception:  # an unusable prior must not block a fresh calibration
                expected_u, band = None, None
        try:
            u_left, u_right, u_center = auto_detect_columns(bgr_image, expected_u, band)
        except CalibrationError:
            if band is None:
                raise
            u_left, u_right, u_center = auto_detect_columns(bgr_image, expected_u)
    else:
        u_left, u_right = float(columns[0]), float(columns[1])
        use_center = columns[2] is not None
        u_center = float(columns[2]) if use_center else 0.5 * (u_left + u_right)
    height, width = np.asarray(bgr_image).shape[:2]
    margin = 3.0
    if u_left <= margin or u_right >= width - 1 - margin:
        raise CalibrationError("Vật bị cắt ở mép ảnh — dời vật vào trong khung hình (cả 2 mép phải thấy rõ)")
    return PoseObservation(x_face, y_left, y_right, u_left, u_right, u_center,
                           int(width), int(height), face.points, x_left, x_right, use_center)


# --------------------------------------------------------------------------- solver

def solve(observations: Sequence[PoseObservation], tx: float = DEFAULT_CAMERA_TX_IN_LASER,
          tz: float = 0.0, pitch: float = 0.0, ty_prior: float = 0.0) -> CalibrationResult:
    """Joint least-squares fit of f and yaw (+ ty when poses differ in depth).

    ``cx`` stays at the image centre (inseparable from ``yaw`` for a forward
    camera).  ``ty`` is estimated only when the poses span at least
    ``MIN_DEPTH_SPREAD_M`` in distance; otherwise ``ty_prior`` is kept.
    """
    from scipy.optimize import least_squares

    obs = list(observations)
    if not obs:
        raise CalibrationError("Chưa có tư thế nào")
    width, height = obs[0].image_width, obs[0].image_height
    if any(o.image_width != width or o.image_height != height for o in obs):
        raise CalibrationError("Các ảnh phải cùng độ phân giải")
    depths = [o.x_face for o in obs]
    estimate_ty = len(obs) >= 2 and (max(depths) - min(depths)) >= MIN_DEPTH_SPREAD_M
    points = np.array([p for o in obs for p, _ in o.correspondences()])
    observed_u = np.array([u for o in obs for _, u in o.correspondences()])
    cx = width / 2.0

    def unpack(params):
        focal, yaw = params[0], params[1]
        ty = params[2] if estimate_ty else ty_prior
        return focal, yaw, ty

    def residuals(params):
        focal, yaw, ty = unpack(params)
        return project_columns(points, focal, cx, tx, ty, tz, pitch, yaw) - observed_u

    guess = [0.9 * width, 0.0] + ([ty_prior] if estimate_ty else [])
    lower = [0.25 * width, -0.35] + ([-0.20] if estimate_ty else [])
    upper = [2.5 * width, 0.35] + ([0.20] if estimate_ty else [])
    fit = least_squares(residuals, guess, bounds=(lower, upper), xtol=1e-12, ftol=1e-12)
    focal, yaw, ty = (float(v) for v in unpack(fit.x))
    res = fit.fun
    rms = float(math.sqrt(float(np.mean(res ** 2))))
    worst = float(np.max(np.abs(res)))
    dof = observed_u.size - len(guess)

    result = CalibrationResult(
        focal_px=focal, cx=cx, cy=height / 2.0, ty=ty, yaw=yaw, tx=float(tx), tz=float(tz),
        pitch=float(pitch), image_width=width, image_height=height, poses=len(obs),
        residual_rms_px=rms, residual_max_px=worst, ty_estimated=estimate_ty, valid=True)
    blocking = []
    if not (MIN_HFOV_DEG <= result.hfov_deg <= MAX_HFOV_DEG):
        blocking.append(f"Góc nhìn ngang {result.hfov_deg:.0f}° bất thường")
    if (abs(yaw) > 0.345 or focal <= lower[0] * 1.01 or focal >= upper[0] * 0.99
            or (estimate_ty and abs(ty) > 0.195)):
        blocking.append("Nghiệm chạm biên tìm kiếm — vật hoặc cột ảnh có thể bị nhận sai")
    if dof > 0 and (rms > MAX_RMS_RESIDUAL_PX or worst > MAX_ABS_RESIDUAL_PX):
        blocking.append(f"Sai số tái chiếu lớn (RMS {rms:.1f}px, max {worst:.1f}px)")
    result.valid = not blocking
    result.reasons.extend(blocking)
    if len(obs) == 1:
        result.reasons.append("Chỉ 1 tư thế: không tự kiểm chứng được và chưa tách được lệch ngang — "
                              "nên chụp đủ 3 tư thế ở 3 khoảng cách")
    elif not estimate_ty:
        result.reasons.append(f"Các tư thế cần chênh khoảng cách ≥ {MIN_DEPTH_SPREAD_M * 100:.0f} cm "
                              "để đo được lệch ngang camera; đang giữ giá trị cũ")
    return result


# --------------------------------------------------------------------------- storage

def user_calibration_dir() -> Path:
    """Operator calibration lives outside the repo (~/.config/mecanum_robot)."""
    base = Path(os.environ.get("XDG_CONFIG_HOME", Path.home() / ".config"))
    return base / "mecanum_robot"


def write_calibration(result: CalibrationResult, out_dir: Optional[Path] = None,
                      laser_in_base: Optional[np.ndarray] = None,
                      source: str = "camera_lidar_autocal") -> tuple[Path, Path]:
    """Write both YAML files in the schema read by camera_lidar_fusion."""
    folder = Path(out_dir) if out_dir is not None else user_calibration_dir()
    folder.mkdir(parents=True, exist_ok=True)
    xyz, rpy = camera_pose_in_base(result, laser_in_base)
    valid = "true" if result.valid else "false"
    k = result.camera_matrix()
    reprojection = max(result.residual_rms_px, 1.0 if result.poses == 1 else 0.1)
    intrinsics = folder / INTRINSICS_FILENAME
    extrinsics = folder / EXTRINSICS_FILENAME
    intrinsics.write_text(
        f"# Generated by {source} (LiDAR-measured flat target, ADR-013). Do not hand-edit.\n"
        f"# poses={result.poses} ty_estimated={str(result.ty_estimated).lower()} "
        f"rms={result.residual_rms_px:.2f}px max={result.residual_max_px:.2f}px "
        f"hfov={result.hfov_deg:.1f}deg; distortion not modelled.\n"
        f"image_width: {result.image_width}\nimage_height: {result.image_height}\n"
        f"camera_matrix: [[{k[0][0]:.3f}, 0.0, {k[0][2]:.2f}], [0.0, {k[1][1]:.3f}, {k[1][2]:.2f}], "
        "[0.0, 0.0, 1.0]]\n"
        "distortion_coefficients: [0.0, 0.0, 0.0, 0.0, 0.0]\n"
        f"reprojection_error: {reprojection:.2f}\n"
        f"calibration_valid: {valid}\n"
        f"calibration_method: lidar_flat_target\ncalibration_poses: {result.poses}\n",
        encoding="utf-8")
    write_extrinsic(xyz, rpy, folder, result.valid, source)
    return intrinsics, extrinsics


def write_extrinsic(camera_xyz_base: Sequence[float], camera_rpy_base: Sequence[float],
                    out_dir: Optional[Path] = None, valid: bool = True,
                    source: str = "camera_lidar_autocal") -> Path:
    """Write only the camera_link pose (used after visual z/pitch refinement)."""
    folder = Path(out_dir) if out_dir is not None else user_calibration_dir()
    folder.mkdir(parents=True, exist_ok=True)
    path = folder / EXTRINSICS_FILENAME
    path.write_text(
        f"# Generated by {source}.\n"
        "# camera_link pose in base_link. z = LiDAR scan-plane height + tz and pitch are priors\n"
        "# (a 2D scan cannot observe them); x/y/yaw come from the measurements named above.\n"
        "camera_pose_base_link:\n"
        "  parent_frame: base_link\n"
        "  child_frame: camera_link\n"
        f"  xyz_m: {[round(float(v), 4) for v in camera_xyz_base]}\n"
        f"  rpy_rad: {[round(float(v), 5) for v in camera_rpy_base]}\n"
        f"calibration_valid: {'true' if valid else 'false'}\n",
        encoding="utf-8")
    return path


def preferred_calibration_path(packaged_path: str) -> str:
    """Use the operator's ~/.config file when present, else the packaged default."""
    candidate = user_calibration_dir() / Path(packaged_path).name
    return str(candidate) if candidate.is_file() else str(packaged_path)


def render_overlay(bgr_image: np.ndarray, scan: Mapping, result: CalibrationResult,
                   raw_c1_angles: Optional[bool] = None,
                   laser_in_base: Optional[np.ndarray] = None) -> tuple[np.ndarray, int]:
    """Preview image with the scan projected using ``result`` (BGR, red dots)."""
    points, _ = scan_points_robot_frame(scan, raw_c1_angles)
    xyz, rpy = camera_pose_in_base(result, laser_in_base)
    transform = optical_from_laser(xyz, rpy, laser_in_base)
    optical = (transform[:3, :3] @ points.T + transform[:3, 3:4]).T
    front = optical[:, 2] > 0.05
    u = result.focal_px * optical[front, 0] / optical[front, 2] + result.cx
    v = result.focal_px * optical[front, 1] / optical[front, 2] + result.cy
    canvas = np.asarray(bgr_image).copy()
    drawn = 0
    for uu, vv in zip(u, v):
        if 0 <= uu < canvas.shape[1] and 0 <= vv < canvas.shape[0]:
            cv2.circle(canvas, (int(uu), int(vv)), 2, (0, 0, 255), -1)
            drawn += 1
    cv2.putText(canvas, f"f={result.focal_px:.0f} ty={result.ty * 100:+.1f}cm rms={result.residual_rms_px:.1f}px "
                f"pts={drawn}", (6, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
    return canvas, drawn
