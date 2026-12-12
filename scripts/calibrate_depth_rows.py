#!/usr/bin/env python3
"""Hiệu chuẩn lệch theo hàng ảnh của camera 3D (ADR-020) — chạy tay, không có UI.

Vì sao: Depth Anything cho mặt phẳng ĐỨNG một độ sâu thay đổi theo hàng ảnh (đo 2026-11-15: phần dưới thùng
gần hơn ~4 cm ở 75 cm). LiDAR 2D chỉ neo một hàng nên fit affine không bù được ⇒ học một bảng g(hàng).

Chuẩn bị: robot đứng yên; một mặt phẳng đứng, đặc (thùng carton) chắn giữa khung hình, cách 0.5–1.2 m; app.py
đang chạy (cần /scan/local). Chạy bằng python của venv (cần onnxruntime):

    ~/.venvs/mecanum_ai/bin/python scripts/calibrate_depth_rows.py            # in bảng, không ghi
    ~/.venvs/mecanum_ai/bin/python scripts/calibrate_depth_rows.py --write    # ghi ~/.config/mecanum_robot/depth_row_gain.yaml
    ~/.venvs/mecanum_ai/bin/python scripts/calibrate_depth_rows.py --check    # chỉ đo, áp bảng hiện có, in sai số
"""
from __future__ import annotations

import argparse
import math
import sys
import time
from datetime import datetime
from pathlib import Path
from urllib.request import urlopen

import numpy as np
import yaml

REPO = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(REPO / "src" / "mecanum_ai"), str(REPO / "src" / "mecanum_robot")]

import cv2  # noqa: E402

from mecanum_ai.depth_3d_node import DepthModel  # noqa: E402
from mecanum_ai.depth_scale import (RowGain, apply_range_offset, estimate_row_gain, fit_frame,  # noqa: E402
                                    lidar_anchors, pixel_rays, sample_map)
from mecanum_ai.geometry import frame_transforms  # noqa: E402
from mecanum_robot.camera_lidar_autocal import user_calibration_dir  # noqa: E402
from mecanum_robot.camera_lidar_fusion import load_calibration, load_extrinsic, scan_to_laser_points  # noqa: E402

CFG = yaml.safe_load((REPO / "src/mecanum_ai/config/depth_3d.yaml").read_text(encoding="utf-8"))
OUT = user_calibration_dir() / "depth_row_gain.yaml"


def grab(n: int, url: str):
    import rclpy
    from sensor_msgs.msg import LaserScan
    rclpy.init()
    node = rclpy.create_node("calibrate_depth_rows")
    latest = {}
    node.create_subscription(LaserScan, "/scan/local", lambda m: latest.__setitem__("s", m), 10)
    frames = []
    try:
        for _ in range(n):
            latest.pop("s", None)
            t0 = time.time()
            while "s" not in latest and time.time() - t0 < 3.0:
                rclpy.spin_once(node, timeout_sec=0.1)
            if "s" not in latest:
                raise SystemExit("Không nhận /scan/local — app.py có đang chạy không?")
            m = latest["s"]
            scan = {"ranges": list(m.ranges), "angle_min": m.angle_min, "angle_increment": m.angle_increment,
                    "range_min": m.range_min, "range_max": m.range_max}
            with urlopen(url, timeout=2.0) as r:
                img = cv2.imdecode(np.frombuffer(r.read(), np.uint8), cv2.IMREAD_REDUCED_COLOR_2)
            frames.append((scan, img))
            time.sleep(0.5)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return frames


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--frames", type=int, default=8)
    ap.add_argument("--snapshot", default=CFG["snapshot_url"])
    ap.add_argument("--write", action="store_true")
    ap.add_argument("--check", action="store_true", help="áp bảng hiện có, chỉ báo sai số")
    ap.add_argument("--refine", action="store_true", help="đo khi đang áp bảng hiện có, nhân phần dư vào bảng")
    a = ap.parse_args(argv)
    udir = user_calibration_dir()
    W, H, K, _D, _ = load_calibration(str(udir / "camera_intrinsics.yaml"))
    xyz, rpy = load_extrinsic(str(udir / "camera_lidar_extrinsics.yaml"))
    T_base_opt, T_opt_laser = frame_transforms(xyz, rpy)
    cx_cam = T_base_opt[0, 3]
    m = CFG["model"]
    model = DepthModel(m["path"], int(m["input_width"]), int(m["input_height"]), True, 4)
    offset = float(CFG.get("lidar_range_offset_m", 0.0))
    existing = RowGain.from_dict(yaml.safe_load(OUT.read_text()) or {}) if OUT.is_file() else None
    use_gain = existing if (a.check or a.refine) else None
    print(f"Model {'GPU' if model.gpu else 'CPU'}; bù LiDAR {offset*100:.1f} cm; "
          f"bảng hiện có: {'có' if existing else 'không'}{' (đang áp)' if use_gain else ''}")

    all_ny, all_ratio, anchor_ny, planes = [], [], [], []
    rows = np.arange(4, H, 8, dtype=np.float64)
    prior = None
    for k, (scan, img) in enumerate(grab(a.frames, a.snapshot)):
        pts = apply_range_offset(scan_to_laser_points(scan), offset)
        dm = model(img)
        u, v, z = lidar_anchors(pts, T_opt_laser, K, W, H)
        fit = fit_frame(dm, u, v, z, K, T_base_opt, W, H, use_floor=False, prior=prior)
        if fit is not None and prior is None:
            prior = fit
        ang = np.degrees(np.arctan2(pts[:, 1], pts[:, 0]))
        front = pts[(np.abs(ang) < 5) & (pts[:, 0] > 0)]
        if fit is None or len(front) < 3:
            print(f"  khung {k}: bỏ (fit={'ok' if fit else 'None'}, điểm trước={len(front)})")
            continue
        x_plane = float(np.median(front[:, 0])) + 0.1028
        # Cột của mặt phẳng: anchor LiDAR nằm trên mặt phẳng (±3 cm).
        laser_x = (np.linalg.inv(T_opt_laser) @ np.vstack((((u - K[0, 2]) / K[0, 0]) * z, ((v - K[1, 2]) / K[1, 1]) * z,
                                                           z, np.ones_like(z))))[0]
        on_plane = np.abs(laser_x + 0.1028 - x_plane) < 0.03
        if on_plane.sum() < 5:
            print(f"  khung {k}: bỏ (mặt phẳng quá hẹp)")
            continue
        u0, u1 = np.percentile(u[on_plane], [10, 90])
        cols = np.arange(u0, u1, 6.0)
        planes.append(x_plane)
        anchor_ny.append(float(np.mean((v[on_plane] - K[1, 2]) / K[1, 1])))
        for vv in rows:
            vs = np.full_like(cols, vv)
            Z = fit.depth(sample_map(dm, cols, vs, W, H, window=0))
            if use_gain is not None:
                Z = Z * use_gain(vs, K[1, 2], K[1, 1])
            pb = (T_base_opt[:3, :3] @ (pixel_rays(cols, vs, K) * Z[:, None]).T).T + T_base_opt[:3, 3]
            x_est = float(np.median(pb[:, 0]))
            ratio = (x_plane - cx_cam) / (x_est - cx_cam)
            if 0.85 < ratio < 1.18:                    # trên mặt phẳng (loại nền phía trên/dưới)
                all_ny.append((vv - K[1, 2]) / K[1, 1])
                all_ratio.append(ratio)
        print(f"  khung {k}: mặt phẳng cách mặt kính {100*(x_plane-0.1806):.1f} cm, cột {u0:.0f}–{u1:.0f}")
    if len(planes) < 3:
        print("Không đủ khung hợp lệ (cần ≥ 3).")
        return 2
    ny = np.asarray(all_ny)
    ratio = np.asarray(all_ratio)
    bins = np.arange(-0.40, 0.4001, 0.05)
    print("\nSai số theo dải hàng (x_ước_lượng − x_thật, cm):")
    for lo, hi in zip(bins[:-1], bins[1:]):
        sel = (ny >= lo) & (ny < hi)
        if sel.sum():
            err = (np.median(planes) - cx_cam) * (1.0 / np.median(ratio[sel]) - 1.0) * 100
            print(f"  ny {lo:+.2f}…{hi:+.2f}: {err:+5.1f} cm  ({int(sel.sum())} mẫu)")
    if a.check:
        return 0
    gain = estimate_row_gain(ny, ratio, bins, anchor_ny=float(np.median(anchor_ny)))
    if gain is None:
        print("Không ước lượng được bảng.")
        return 3
    if a.refine and existing is not None:
        g_old = np.interp(np.asarray(gain.ny), np.asarray(existing.ny), np.asarray(existing.gain))
        gain = RowGain(tuple(gain.ny), tuple(float(x) for x in g_old * np.asarray(gain.gain)))
        gain = gain.normalized_at(float(np.median(anchor_ny)))
    print("\nBảng g(ny):", ", ".join(f"{n:+.2f}:{g:.3f}" for n, g in zip(gain.ny, gain.gain)))
    if not a.write:
        print("Chưa ghi (thêm --write).")
        return 0
    data = gain.to_dict()
    data["meta"] = {"created": datetime.now().strftime("%Y-%m-%d %H:%M"), "frames": len(planes),
                    "plane_from_lens_cm": round(100 * (float(np.median(planes)) - 0.1806), 1),
                    "anchor_ny": round(float(np.median(anchor_ny)), 4), "method": "vertical plane, ADR-020"}
    OUT.write_text("# Bù lệch theo hàng ảnh của Depth Anything (scripts/calibrate_depth_rows.py, ADR-020)\n"
                   + yaml.safe_dump(data, sort_keys=False, allow_unicode=True), encoding="utf-8")
    print(f"Đã ghi {OUT}. depth_3d tự nạp lại.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
