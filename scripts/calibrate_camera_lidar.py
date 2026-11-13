#!/usr/bin/env python3
"""Camera <-> LiDAR calibration from the command line, without a checkerboard.

The dashboard panel "Hiệu chuẩn camera↔LiDAR" is the normal way to calibrate.
This CLI uses the same code (``mecanum_robot.camera_lidar_autocal``, ADR-013)
for headless use and debugging.

One flat, light-coloured target (cardboard box, A3 sheet on a board) stands in
front of the robot.  Each pose = one camera snapshot + one LiDAR scan.  Capture
the target NEAR (~0.6 m), MIDDLE (~0.9 m) and FAR (~1.3 m); poses at different
depths make the camera's lateral offset observable and over-determine the fit,
so the RMS reprojection residual decides ``calibration_valid``.

Typical use (robot stationary, run on the laptop with the app's DDS env):

    # interactive: press Enter after moving the target, 3 times
    python3 scripts/calibrate_camera_lidar.py --poses 3 \
        --snapshot http://172.26.128.1:8080/snapshot --write

    # offline: saved scan JSON files + images, one --pose per capture
    python3 scripts/calibrate_camera_lidar.py \
        --pose left.json left.jpg --pose mid.json mid.jpg --pose right.json right.jpg

Output goes to ~/.config/mecanum_robot/ (operator calibration lives outside the
repo); the overlay PNG must be inspected before trusting the result.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import time
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src" / "mecanum_robot"))
from mecanum_robot import camera_lidar_autocal as cal  # noqa: E402


def load_scan_json(path: str) -> dict:
    with open(path, "r", encoding="utf-8") as stream:
        data = json.load(stream)
    for key in ("ranges", "angle_min", "angle_increment"):
        if key not in data:
            raise SystemExit(f"{path}: missing '{key}'")
    return data


def capture_scan(topic: str, timeout_s: float) -> dict:
    """Grab one LaserScan and return it in the JSON shape used by --pose."""
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan

    if not rclpy.ok():
        rclpy.init()
    node = Node("camera_lidar_calibration_probe")
    box: dict = {}

    def on_scan(msg: LaserScan) -> None:
        if "ranges" not in box:
            box.update(ranges=list(msg.ranges), angle_min=float(msg.angle_min),
                       angle_increment=float(msg.angle_increment), range_min=float(msg.range_min),
                       range_max=float(msg.range_max), frame_id=msg.header.frame_id)

    node.create_subscription(LaserScan, topic, on_scan, qos_profile_sensor_data)
    start = time.time()
    while "ranges" not in box and time.time() - start < timeout_s:
        rclpy.spin_once(node, timeout_sec=0.2)
    node.destroy_node()
    if "ranges" not in box:
        raise SystemExit(f"no LaserScan received on {topic} within {timeout_s:.0f}s")
    return box


def read_image(source: str) -> np.ndarray:
    if source.startswith("http"):
        import urllib.request

        data = urllib.request.urlopen(source, timeout=10).read()
        image = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
    else:
        image = cv2.imread(source, cv2.IMREAD_COLOR)
    if image is None:
        raise SystemExit(f"could not read image {source}")
    return image


REPO_CONFIG = Path(__file__).resolve().parents[1] / "src" / "mecanum_robot" / "config"


def build_predict():
    """Use the current calibration (user ~/.config first, then repo default) as a prior."""
    from mecanum_robot.camera_lidar_fusion import load_calibration, load_extrinsic

    try:
        _w, _h, K, _D, _e = load_calibration(cal.preferred_calibration_path(str(REPO_CONFIG / cal.INTRINSICS_FILENAME)))
        xyz, rpy = load_extrinsic(cal.preferred_calibration_path(str(REPO_CONFIG / cal.EXTRINSICS_FILENAME)))
    except (OSError, ValueError, KeyError, TypeError):
        return None, None
    in_laser = np.linalg.inv(cal.default_laser_in_base()) @ np.append(xyz, 1.0)
    return (lambda xf, yl, yr: cal.predict_columns(xf, yl, yr, K, xyz, rpy)), float(in_laser[1])


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--pose", nargs=2, action="append", metavar=("SCAN_JSON", "IMAGE"),
                        help="offline capture; repeat for every pose")
    parser.add_argument("--poses", type=int, default=0,
                        help="live mode: number of poses to capture interactively (recommended 3)")
    parser.add_argument("--snapshot", help="live mode: camera snapshot URL or file")
    parser.add_argument("--scan-topic", default="/scan_full")
    parser.add_argument("--u-left", type=float, help="single-pose manual target columns")
    parser.add_argument("--u-right", type=float)
    parser.add_argument("--u-center", type=float)
    parser.add_argument("--tx", type=float, default=cal.DEFAULT_CAMERA_TX_IN_LASER,
                        help="camera x in the laser frame (CAD)")
    parser.add_argument("--ty", type=float, default=None,
                        help="camera y in the laser frame; prior used when poses share one depth "
                             "(default: current calibration)")
    parser.add_argument("--tz", type=float, default=0.0, help="camera z in the laser frame (prior)")
    parser.add_argument("--pitch", type=float, default=0.0, help="camera pitch rad (prior)")
    parser.add_argument("--out-dir", default=str(cal.user_calibration_dir()))
    parser.add_argument("--write", action="store_true", help="write the YAML files")
    parser.add_argument("--overlay", default="calibration_overlay.png")
    args = parser.parse_args()

    captures: list[tuple[dict, np.ndarray]] = []
    if args.pose:
        captures = [(load_scan_json(scan), read_image(image)) for scan, image in args.pose]
    else:
        if not args.snapshot:
            parser.error("give --pose SCAN IMAGE (offline) or --snapshot URL (live)")
        count = max(1, args.poses)
        for index in range(count):
            if count > 1:
                where = ("NEAR ~0.6 m", "MIDDLE ~0.9 m", "FAR ~1.3 m")[index] if count == 3 else f"#{index + 1}"
                input(f"Place the target {where} (both edges visible), then press Enter...")
            captures.append((capture_scan(args.scan_topic, 25.0), read_image(args.snapshot)))

    columns = (args.u_left, args.u_right, args.u_center) if len(captures) == 1 else None
    predict, ty_prior = build_predict()
    if args.ty is None:
        args.ty = ty_prior if ty_prior is not None else 0.0
    observations = []
    for index, (scan, image) in enumerate(captures, start=1):
        try:
            obs = cal.make_observation(scan, image, columns=columns, predict=predict)
        except cal.CalibrationError as exc:
            raise SystemExit(f"pose {index}: {exc}") from exc
        observations.append(obs)
        print(f"[pose {index}] face x={obs.x_face:.3f} m  y={obs.y_right:+.3f}..{obs.y_left:+.3f} m  "
              f"u={obs.u_left:.1f}..{obs.u_right:.1f} (centre {obs.u_center:.1f})")

    result = cal.solve(observations, tx=args.tx, tz=args.tz, pitch=args.pitch, ty_prior=args.ty)
    print(f"[fit] f={result.focal_px:.1f}px  HFOV={result.hfov_deg:.1f}deg  "
          f"ty={result.ty:+.4f} m{'' if result.ty_estimated else ' (prior)'}  "
          f"yaw={math.degrees(result.yaw):+.2f}deg  rms={result.residual_rms_px:.2f}px  "
          f"max={result.residual_max_px:.2f}px  -> {'VALID' if result.valid else 'NOT VALID'}")
    for reason in result.reasons:
        print(f"[note] {reason}")

    canvas, drawn = cal.render_overlay(captures[-1][1], captures[-1][0], result)
    cv2.imwrite(args.overlay, canvas)
    print(f"[overlay] {args.overlay} ({drawn} projected points)")

    if not args.write:
        print("[dry-run] nothing written; re-run with --write")
        return
    if not result.valid:
        raise SystemExit("[write] refused: calibration is not valid")
    intrinsics, extrinsics = cal.write_calibration(result, Path(args.out_dir), source="calibrate_camera_lidar.py")
    print(f"[write] {intrinsics} and {extrinsics}")


if __name__ == "__main__":
    main()
