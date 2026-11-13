#!/usr/bin/env python3
"""Camera <-> LiDAR calibration without a checkerboard or 25 saved photos.

Idea
----
A 2D LiDAR already knows the true 3D position of every vertical surface it can
see.  Put one flat, well-lit target in front of the robot, let the LiDAR measure
it, find the same target's left/right/centre columns in one RGB frame, and the
pinhole model gives the focal length and the camera's lateral placement:

    u_left   = cx - f * (y_left  - ty) / (x_face - tx)
    u_center = cx - f * (y_center- ty) / (x_face - tx)
    u_right  = cx - f * (y_right - ty) / (x_face - tx)

Three horizontal constraints, three unknowns (ty, yaw, f).  Because the LiDAR
gives absolute millimetres, no ruler and no box measurement are required - only
the target has to be visible to both sensors at the same time.

What is *not* measured this way: the principal point (assumed at the image
centre), lens distortion (written as zero) and the target's height, so ``z`` and
``pitch`` are only bounded and stay operator-provided priors.  See
docs/ADR-005 for the accuracy discussion.

Typical use
-----------
    # 1. capture a scan (the gateway publishes /scan_full, raw C1M1 angles)
    python3 scripts/calibrate_camera_lidar.py --scan-topic /scan_full \
        --snapshot http://192.168.137.67:8080/snapshot --write

    # 2. or reuse a saved scan and set the target columns by hand
    python3 scripts/calibrate_camera_lidar.py --scan scan.json \
        --snapshot box.jpg --u-left 100 --u-right 595 --u-center 347.5 --write

Always inspect the ``*_overlay.png`` the script writes before trusting it.
"""

from __future__ import annotations

import argparse
import json
import math
from pathlib import Path

import cv2
import numpy as np
import yaml
from scipy.optimize import least_squares

IMAGE_WIDTH = 640
IMAGE_HEIGHT = 480

# base_link -> laser height (urdf/mecanum_robot.urdf.xacro, laser_joint)
LASER_X = 0.1028
LASER_Z = 0.1800506


def load_scan_json(path: str) -> dict:
    with open(path, "r", encoding="utf-8") as stream:
        data = json.load(stream)
    for key in ("ranges", "angle_min", "angle_increment"):
        if key not in data:
            raise SystemExit(f"{path}: missing '{key}'")
    return data


def capture_scan(topic: str, timeout_s: float) -> dict:
    """Grab one LaserScan and return it in the same JSON shape as the file path."""
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import LaserScan

    rclpy.init()
    node = Node("camera_lidar_calibration_probe")
    box: dict = {}

    def on_scan(msg: LaserScan) -> None:
        if "ranges" not in box:
            box["ranges"] = list(msg.ranges)
            box["angle_min"] = float(msg.angle_min)
            box["angle_increment"] = float(msg.angle_increment)
            box["range_min"] = float(msg.range_min)
            box["range_max"] = float(msg.range_max)
            box["frame_id"] = msg.header.frame_id

    node.create_subscription(LaserScan, topic, on_scan, 10)
    deadline = timeout_s
    import time

    start = time.time()
    while "ranges" not in box and time.time() - start < deadline:
        rclpy.spin_once(node, timeout_sec=0.2)
    node.destroy_node()
    rclpy.shutdown()
    if "ranges" not in box:
        raise SystemExit(f"no LaserScan received on {topic} within {timeout_s:.0f}s")
    return box


def robot_frame_points(scan: dict) -> tuple[np.ndarray, np.ndarray]:
    """Raw C1M1 angles -> robot frame (X = nose, Y = left).

    ``/scan_full`` counts from the rear, so the robot-frame angle is
    ``raw - pi``; ``/scan/local`` is already rotated and must not be shifted.
    """
    ranges = np.asarray(scan["ranges"], dtype=np.float64)
    angles = float(scan["angle_min"]) + np.arange(ranges.size) * float(scan["angle_increment"])
    if scan.get("frame_id", "laser") == "laser" and float(scan["angle_min"]) <= -math.pi + 1e-3:
        angles = angles - math.pi
    # wrap to (-pi, pi] so the nose is a single contiguous run at +/-180 -> 0
    angles = (angles + math.pi) % (2.0 * math.pi) - math.pi
    rmin = float(scan.get("range_min", 0.05))
    rmax = float(scan.get("range_max", 12.0))
    valid = np.isfinite(ranges) & (ranges >= max(rmin, 0.10)) & (ranges <= min(rmax, 8.0))
    r, a = ranges[valid], angles[valid]
    order = np.argsort(a)
    r, a = r[order], a[order]
    return np.column_stack((r * np.cos(a), r * np.sin(a), np.zeros_like(r))), a


def find_front_face(points: np.ndarray, angles: np.ndarray,
                    half_angle_deg: float = 32.0, min_range: float = 0.30) -> tuple[float, float, float]:
    """Return (x_face, y_left, y_right) of the dominant target in front.

    ``y_left`` is the largest +Y (robot left) of the run, ``y_right`` the most
    negative.  The run is the longest contiguous angular cluster close to the
    nose that is not the robot's own body (min_range).
    """
    deg = np.degrees(angles)
    near = np.abs(deg) <= half_angle_deg
    radius = np.hypot(points[:, 0], points[:, 1])
    near &= radius >= min_range
    if near.sum() < 8:
        raise SystemExit("not enough LiDAR points in front of the robot "
                         f"(+-{half_angle_deg:.0f} deg, >{min_range:.2f} m)")

    idx = np.where(near)[0]
    # split on angular gaps *and* on range jumps: a flat target at 0.8 m next to
    # a wall at 1.5 m is one angular run but two depth runs.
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
        raise SystemExit("could not isolate a flat target in front of the robot")
    # the calibration target is the closest sustained surface in the window
    run = min(candidates, key=lambda r: float(np.median(radius[r])))
    sel = points[run]
    # x_face = median depth, edges = extreme lateral offsets
    x_face = float(np.median(sel[:, 0]))
    y_left = float(np.max(sel[:, 1]))
    y_right = float(np.min(sel[:, 1]))
    print(f"[lidar] target: {len(run)} pts  x_face={x_face:.4f} m  "
          f"y_left={y_left:+.4f} m  y_right={y_right:+.4f} m  width={y_left - y_right:.4f} m")
    return x_face, y_left, y_right


def auto_detect_columns(image: np.ndarray) -> tuple[float, float, float]:
    """Bounding box of the brightest elongated blob (the calibration target)."""
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    _, mask = cv2.threshold(gray, 135, 255, cv2.THRESH_BINARY)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    best = None
    for contour in contours:
        x, y, w, h = cv2.boundingRect(contour)
        if w * h < 4000 or w < 2 * h:
            continue
        if best is None or cv2.contourArea(contour) > best[0]:
            best = (cv2.contourArea(contour), x, y, w, h)
    if best is None:
        raise SystemExit("could not auto-detect the target; pass --u-left/--u-right/--u-center")
    _, x, y, w, h = best
    u_left, u_right = float(x), float(x + w)
    u_center = 0.5 * (u_left + u_right)
    print(f"[image] auto target bbox u={x}..{x + w}  v={y}..{y + h}  "
          f"-> u_left={u_left:.1f} u_right={u_right:.1f} u_center={u_center:.1f}")
    return u_left, u_right, u_center


def rpy_to_matrix(roll: float, pitch: float, yaw: float) -> np.ndarray:
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


R_LINK_TO_OPTICAL = np.array([[0.0, -1.0, 0.0],
                              [0.0, 0.0, -1.0],
                              [1.0, 0.0, 0.0]])


def solve_horizontal(x_face, y_left, y_right, u_left, u_right, u_center,
                     tx: float, principal_x: float) -> tuple[float, float, float, float]:
    """Solve (ty, yaw, f) from the three horizontal constraints."""
    target_y_centre = 0.5 * (y_left + y_right)
    observations = [(y_left, u_left), (y_right, u_right), (target_y_centre, u_center)]

    def residuals(params: np.ndarray) -> np.ndarray:
        ty, yaw, focal = params
        rotation = rpy_to_matrix(0.0, 0.0, yaw)
        out = []
        for y_target, u_obs in observations:
            point = np.array([x_face, y_target, 0.0]) - np.array([tx, ty, 0.0])
            optical = R_LINK_TO_OPTICAL @ (rotation.T @ point)
            out.append(focal * optical[0] / optical[2] + principal_x - u_obs)
        return np.array(out)

    guess = [0.0, 0.0, 700.0]
    result = least_squares(residuals, guess, bounds=([-0.20, -0.35, 250.0], [0.20, 0.35, 1500.0]),
                           xtol=1e-14, ftol=1e-14)
    ty, yaw, focal = result.x
    return float(ty), float(yaw), float(focal), float(np.abs(result.fun).max())


def render_overlay(image, scan, extrinsics_xyz, extrinsics_rpy, focal, principal, path):
    points, _ = robot_frame_points(scan)
    rotation = rpy_to_matrix(*extrinsics_rpy)
    # points are in the LASER frame; the YAML pose is base_link -> camera_link
    camera_in_laser = np.asarray(extrinsics_xyz, dtype=np.float64) - np.array([LASER_X, 0.0, LASER_Z])
    rel = (rotation.T @ (points - camera_in_laser).T).T
    optical = (R_LINK_TO_OPTICAL @ rel.T).T
    front = optical[:, 2] > 0.05
    u = focal * optical[front, 0] / optical[front, 2] + principal[0]
    v = focal * optical[front, 1] / optical[front, 2] + principal[1]
    canvas = image.copy()
    drawn = 0
    for uu, vv in zip(u, v):
        if 0 <= uu < canvas.shape[1] and 0 <= vv < canvas.shape[0]:
            cv2.circle(canvas, (int(uu), int(vv)), 2, (0, 0, 255), -1)
            drawn += 1
    cv2.putText(canvas, f"f={focal:.0f}  points in frame={drawn}", (6, 18),
                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1)
    cv2.imwrite(path, canvas)
    print(f"[overlay] {path}  ({drawn} projected points inside the image)")
    return drawn


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--snapshot", required=True, help="image file or http(s) URL")
    parser.add_argument("--scan", help="JSON file with ranges/angle_min/angle_increment")
    parser.add_argument("--scan-topic", default="/scan_full", help="used when --scan is absent")
    parser.add_argument("--u-left", type=float, help="left column (px) of the target")
    parser.add_argument("--u-right", type=float, help="right column (px) of the target")
    parser.add_argument("--u-center", type=float, help="column of the target centre (px)")
    parser.add_argument("--tx", type=float, default=0.052,
                        help="camera x in the laser frame (default: CAD 0.155 - laser 0.1028)")
    parser.add_argument("--tz", type=float, default=0.0,
                        help="camera z in the laser frame (prior; only bounded by the data)")
    parser.add_argument("--pitch", type=float, default=0.0, help="camera pitch (rad, prior)")
    parser.add_argument("--out-dir", default="src/mecanum_robot/config")
    parser.add_argument("--write", action="store_true", help="write the three YAML files")
    parser.add_argument("--overlay", default="calibration_overlay.png")
    args = parser.parse_args()

    scan = load_scan_json(args.scan) if args.scan else capture_scan(args.scan_topic, 25.0)
    if args.snapshot.startswith("http"):
        import urllib.request

        data = urllib.request.urlopen(args.snapshot, timeout=10).read()
        image = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
    else:
        image = cv2.imread(args.snapshot, cv2.IMREAD_COLOR)
    if image is None:
        raise SystemExit("could not read the snapshot")
    height, width = image.shape[:2]
    principal = (width / 2.0, height / 2.0)

    points, angles = robot_frame_points(scan)
    x_face, y_left, y_right = find_front_face(points, angles)

    if args.u_left is None or args.u_right is None:
        u_left, u_right, u_center = auto_detect_columns(image)
    else:
        u_left, u_right = args.u_left, args.u_right
        u_center = args.u_center if args.u_center is not None else 0.5 * (u_left + u_right)

    ty, yaw, focal, residual = solve_horizontal(
        x_face, y_left, y_right, u_left, u_right, u_center, args.tx, principal[0])
    print(f"[fit] ty={ty:+.4f} m  yaw={math.degrees(yaw):+.2f} deg  f={focal:.1f} px  "
          f"max residual={residual:.2f} px")
    print(f"[fit] horizontal FOV={2 * math.degrees(math.atan(principal[0] / focal)):.1f} deg")

    xyz = [LASER_X + args.tx, ty, LASER_Z + args.tz]
    rpy = [0.0, args.pitch, yaw]
    print(f"[pose] camera_link in base_link: xyz={[round(v, 4) for v in xyz]}  "
          f"rpy_deg={[round(math.degrees(v), 2) for v in rpy]}")

    render_overlay(image, scan, xyz, rpy, focal, principal, args.overlay)

    if not args.write:
        print("[dry-run] nothing written; re-run with --write to update the YAML files")
        return

    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / "camera_intrinsics.yaml").write_text(
        "# Generated by scripts/calibrate_camera_lidar.py; do not hand-invent values.\n"
        "# Single-plane fit: principal point at the image centre, distortion uncharacterised.\n"
        f"image_width: {width}\nimage_height: {height}\n"
        f"camera_matrix: [[{focal:.3f}, 0.0, {principal[0]:.1f}], "
        f"[0.0, {focal:.3f}, {principal[1]:.1f}], [0.0, 0.0, 1.0]]\n"
        "distortion_coefficients: [0.0, 0.0, 0.0, 0.0, 0.0]\n"
        f"reprojection_error: {max(1.0, residual):.1f}\n"
        "calibration_valid: true\n",
        encoding="utf-8",
    )
    (out_dir / "camera_lidar_extrinsics.yaml").write_text(
        "# Generated by scripts/calibrate_camera_lidar.py; do not hand-invent values.\n"
        "# camera_link (mechanical frame) pose in base_link.  ty/yaw/f come from the\n"
        "# LiDAR-measured target; x is the CAD offset and z/pitch stay operator priors.\n"
        "camera_pose_base_link:\n"
        "  parent_frame: base_link\n"
        "  child_frame: camera_link\n"
        f"  xyz_m: {[round(v, 4) for v in xyz]}\n"
        f"  rpy_rad: {[round(v, 5) for v in rpy]}\n"
        "calibration_valid: true\n",
        encoding="utf-8",
    )
    print(f"[write] {out_dir}/camera_intrinsics.yaml and camera_lidar_extrinsics.yaml updated")


if __name__ == "__main__":
    main()
