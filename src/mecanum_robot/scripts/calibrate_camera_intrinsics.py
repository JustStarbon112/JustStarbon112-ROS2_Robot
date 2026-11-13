#!/usr/bin/env python3
"""Calibrate intrinsics from dashboard-saved checkerboard images."""
import argparse
import hashlib
from pathlib import Path
import sys

import cv2
import numpy as np
import yaml


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("image_dir", type=Path, help="Images saved by the dashboard")
    parser.add_argument("output", type=Path, help="Output camera_intrinsics.yaml")
    parser.add_argument("--columns", type=int, default=9, help="Inner checkerboard corners horizontally")
    parser.add_argument("--rows", type=int, default=6, help="Inner checkerboard corners vertically")
    parser.add_argument("--square-size-m", type=float, required=True, help="Measured checker square side in meters")
    parser.add_argument("--minimum-views", type=int, default=25)
    args = parser.parse_args()
    if args.columns < 2 or args.rows < 2 or args.square_size_m <= 0 or args.minimum_views < 25:
        parser.error("Board dimensions and square size must be positive; minimum views cannot be below 25")

    pattern = (args.columns, args.rows)
    obj_template = np.zeros((args.columns * args.rows, 3), np.float32)
    obj_template[:, :2] = np.mgrid[0:args.columns, 0:args.rows].T.reshape(-1, 2)
    obj_template[:, :2] *= args.square_size_m
    object_points, image_points = [], []
    image_size = None
    accepted = 0
    seen_images = set()
    view_centers, view_angles = [], []
    files = sorted(p for p in args.image_dir.iterdir() if p.suffix.lower() in {".png", ".jpg", ".jpeg"})
    for path in files:
        image = cv2.imread(str(path))
        if image is None:
            print(f"skip unreadable: {path}")
            continue
        size = (image.shape[1], image.shape[0])
        digest = hashlib.sha256(image.tobytes()).digest()
        if digest in seen_images:
            print(f"skip duplicate view: {path}")
            continue
        seen_images.add(digest)
        if image_size is not None and size != image_size:
            print(f"skip resolution mismatch: {path}")
            continue
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        found, corners = cv2.findChessboardCorners(gray, pattern,
            cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE)
        if not found:
            print(f"skip no checkerboard: {path}")
            continue
        corners = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1),
            (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_MAX_ITER, 40, 1e-4))
        image_size = size
        object_points.append(obj_template.copy())
        image_points.append(corners)
        corner_array = corners.reshape((-1, 2))
        center = corner_array.mean(axis=0)
        view_centers.append((float(center[0] / size[0]), float(center[1] / size[1])))
        edge = corners.reshape((args.rows, args.columns, 2))[0, -1] - corners.reshape((args.rows, args.columns, 2))[0, 0]
        view_angles.append(float(np.degrees(np.arctan2(edge[1], edge[0]))))
        accepted += 1
        print(f"accepted {accepted}: {path.name}")
    if accepted < args.minimum_views:
        print(f"Need {args.minimum_views} valid views; found {accepted}. No output written.", file=sys.stderr)
        return 2
    centers = np.asarray(view_centers)
    if np.ptp(centers[:, 0]) < 0.20 or np.ptp(centers[:, 1]) < 0.15 or np.ptp(view_angles) < 10.0:
        print("Views lack pose diversity: move the board across the image and tilt it by at least 10 degrees.", file=sys.stderr)
        return 2

    rms, K, distortion, rvecs, tvecs = cv2.calibrateCamera(
        object_points, image_points, image_size, None, None)
    errors = []
    for obj, observed, rvec, tvec in zip(object_points, image_points, rvecs, tvecs):
        projected, _ = cv2.projectPoints(obj, rvec, tvec, K, distortion)
        errors.append(float(cv2.norm(observed, projected, cv2.NORM_L2) / len(projected) ** 0.5))
    reprojection = float(np.mean(errors))
    result = {
        "image_width": int(image_size[0]),
        "image_height": int(image_size[1]),
        "camera_matrix": K.tolist(),
        "distortion_coefficients": distortion.reshape(-1).tolist(),
        "reprojection_error": reprojection,
        "calibration_valid": bool(np.isfinite(K).all() and np.isfinite(distortion).all()
                                   and np.isfinite(reprojection) and K[0, 0] > 0 and K[1, 1] > 0),
        "valid_views": accepted,
        "checkerboard_inner_corners": [args.columns, args.rows],
        "square_size_m": args.square_size_m,
        "opencv_rms": float(rms),
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(yaml.safe_dump(result, sort_keys=False), encoding="utf-8")
    print(f"Saved {args.output}; valid views={accepted}, reprojection={reprojection:.4f} px")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
