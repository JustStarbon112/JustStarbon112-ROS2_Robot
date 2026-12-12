#!/usr/bin/env python3
"""Hiệu chuẩn góc ngóc/cúi (pitch) của camera cho chế độ 3D (ADR-017) — chạy tay, không có nút dashboard.

LiDAR 2D không đo được pitch; ADR-014 đang giả định 0. Đo 2026-11-15 cho thấy camera ngóc lên
~10° nên điểm LiDAR chiếu sai hàng ⇒ hiệu chỉnh độ sâu 3D sai. Hai cách:

A) Tự động bằng thùng (khuyến nghị):
   robot đứng yên, đặt một thùng có MÉP TRÊN NẰM NGANG ở giữa, mặt trước cách camera 0.5–1.5 m,
   phía sau thùng là nền khác màu. Cần app.py đang chạy (để có /scan/local).
     python3 scripts/calibrate_camera_pitch.py --box-height 0.35            # chỉ in + ảnh kiểm tra
     python3 scripts/calibrate_camera_pitch.py --box-height 0.35 --write    # ghi ~/.config
B) Nhập tay góc đo bằng app thước thuỷ điện thoại đặt trên nóc camera (dương = ngóc lên):
     python3 scripts/calibrate_camera_pitch.py --pitch-up-deg 9.5 --write

Chỉ sửa rpy_rad[1] trong ~/.config/mecanum_robot/camera_lidar_extrinsics.yaml (có backup .bak-*).
"""
from __future__ import annotations

import argparse
import math
import shutil
import sys
import time
from datetime import datetime
from pathlib import Path
from urllib.request import urlopen

import numpy as np
import yaml

REPO = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(REPO / "src" / "mecanum_ai"), str(REPO / "src" / "mecanum_robot")]

from mecanum_ai.pitch_calib import (find_top_edge_row, front_target, lateral_to_columns,  # noqa: E402
                                    median_angle, pitch_up_from_edge)
from mecanum_robot.camera_lidar_autocal import (default_laser_in_base,  # noqa: E402
                                                user_calibration_dir)
from mecanum_robot.camera_lidar_fusion import load_calibration, scan_to_laser_points  # noqa: E402

USER_DIR = user_calibration_dir()
EXTR = USER_DIR / "camera_lidar_extrinsics.yaml"
INTR = USER_DIR / "camera_intrinsics.yaml"


def default_snapshot_url() -> str:
    for url in ("http://127.0.0.1:8090/snapshot",):
        try:
            with urlopen(url.replace("/snapshot", "/state"), timeout=0.5):
                return url
        except OSError:
            pass
    sys.path.insert(0, str(REPO / "src" / "mecanum_ai"))
    from mecanum_ai.camera_hub import default_upstream_url
    return default_upstream_url().replace("/stream", "/snapshot")


def grab_scans_and_images(n: int, snapshot_url: str):
    import cv2
    import rclpy
    from sensor_msgs.msg import LaserScan
    rclpy.init()
    node = rclpy.create_node("calibrate_camera_pitch")
    latest = {}
    node.create_subscription(LaserScan, "/scan/local", lambda m: latest.__setitem__("scan", m), 10)
    out = []
    try:
        for i in range(n):
            latest.pop("scan", None)
            t0 = time.time()
            while "scan" not in latest and time.time() - t0 < 3.0:
                rclpy.spin_once(node, timeout_sec=0.1)
            if "scan" not in latest:
                raise SystemExit("Không nhận được /scan/local — app.py có đang chạy không?")
            m = latest["scan"]
            scan = {"ranges": list(m.ranges), "angle_min": m.angle_min, "angle_increment": m.angle_increment,
                    "range_min": m.range_min, "range_max": m.range_max}
            with urlopen(snapshot_url, timeout=2.0) as r:
                img = cv2.imdecode(np.frombuffer(r.read(), np.uint8), cv2.IMREAD_COLOR)
            out.append((scan, img))
            time.sleep(0.4)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return out


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    g = p.add_mutually_exclusive_group(required=True)
    g.add_argument("--box-height", type=float, help="chiều cao mép trên của thùng (m), đo bằng thước")
    g.add_argument("--pitch-up-deg", type=float, help="góc ngóc lên đo tay (độ), dương = ngóc lên")
    p.add_argument("--frames", type=int, default=6)
    p.add_argument("--snapshot", default=None)
    p.add_argument("--preview", default="camera_pitch_check.png")
    p.add_argument("--write", action="store_true")
    a = p.parse_args(argv)

    data = yaml.safe_load(EXTR.read_text(encoding="utf-8"))
    pose = data["camera_pose_base_link"]
    xyz = [float(v) for v in pose["xyz_m"]]
    rpy = [float(v) for v in pose["rpy_rad"]]
    print(f"Hiện tại: xyz={xyz} rpy={rpy} (pitch_up = {math.degrees(-rpy[1]):+.2f}°)")

    if a.pitch_up_deg is not None:
        pitch_up = math.radians(a.pitch_up_deg)
        method = f"đo tay {a.pitch_up_deg:+.2f}°"
    else:
        import cv2
        W, H, K, _D, _ = load_calibration(str(INTR))
        fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
        url = a.snapshot or default_snapshot_url()
        print(f"Lấy {a.frames} khung từ {url} + /scan/local ...")
        t_base_laser = default_laser_in_base()
        v_lo = int(cy - fy * math.tan(math.radians(30)))
        v_hi = int(cy + fy * math.tan(math.radians(30)))
        estimates, last = [], None
        for scan, img in grab_scans_and_images(a.frames, url):
            pts = scan_to_laser_points(scan)
            base = (t_base_laser[:3, :3] @ pts.T).T + t_base_laser[:3, 3]
            tgt = front_target(base[:, :2], camera_x_m=xyz[0])
            if tgt is None:
                print("  khung bỏ: không thấy thùng ngay trước robot (±12°, ≤ 2 m)")
                continue
            ul, ur = lateral_to_columns(tgt, fx, cx, rpy[2])
            gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
            edge = find_top_edge_row(gray, ul, ur, max(0, v_lo), min(H - 1, v_hi))
            if edge is None:
                print("  khung bỏ: không tìm được mép trên")
                continue
            v, strength = edge
            th = pitch_up_from_edge(v, a.box_height, tgt.forward_m, xyz[2], fy, cy)
            estimates.append(th)
            last = (img, v, ul, ur, tgt)
            print(f"  thùng cách camera {tgt.forward_m:.3f} m, cột {ul:.0f}–{ur:.0f}, mép trên v={v:.1f} "
                  f"(độ mạnh {strength:.0f}) ⇒ ngóc lên {math.degrees(th):+.2f}°")
        if len(estimates) < 3:
            print("Không đủ khung hợp lệ (cần ≥ 3). Kiểm tra vị trí thùng / nền phía sau.")
            return 2
        pitch_up = median_angle(estimates)
        spread = math.degrees(max(estimates) - min(estimates))
        method = f"thùng cao {a.box_height} m, {len(estimates)} khung, chênh {spread:.2f}°"
        if spread > 1.5:
            print(f"CẢNH BÁO: các khung lệch nhau {spread:.2f}° (> 1.5°) — kết quả kém tin cậy.")
        if last is not None and a.preview:
            img, v, ul, ur, _ = last
            cv2.line(img, (int(min(ul, ur)), int(round(v))), (int(max(ul, ur)), int(round(v))), (0, 0, 255), 2)
            v_lidar = cy + fy * math.tan(pitch_up)  # mặt quét LiDAR ≈ ngang tầm camera (cùng độ cao)
            cv2.line(img, (0, int(round(v_lidar))), (W - 1, int(round(v_lidar))), (0, 255, 0), 1)
            cv2.imwrite(a.preview, img)
            print(f"Ảnh kiểm tra: {a.preview} (đỏ = mép trên tìm được, xanh = mặt quét LiDAR sau hiệu chỉnh)")

    new_rpy = [rpy[0], -pitch_up, rpy[2]]
    print(f"Kết quả ({method}): ngóc lên {math.degrees(pitch_up):+.2f}° ⇒ rpy_rad = {[round(v, 5) for v in new_rpy]}")
    if not a.write:
        print("Chưa ghi (thêm --write để lưu).")
        return 0
    backup = EXTR.with_name(EXTR.name + datetime.now().strftime(".bak-%Y%m%d-%H%M%S"))
    shutil.copy2(EXTR, backup)
    pose["rpy_rad"] = [round(v, 6) for v in new_rpy]
    header = (f"# Pitch cập nhật {datetime.now():%Y-%m-%d %H:%M} bằng scripts/calibrate_camera_pitch.py ({method}).\n"
              + "".join(l + "\n" for l in EXTR.read_text(encoding="utf-8").splitlines() if l.startswith("#")))
    EXTR.write_text(header + yaml.safe_dump(data, sort_keys=False, allow_unicode=True), encoding="utf-8")
    print(f"Đã ghi {EXTR} (backup {backup.name}). depth_3d tự nạp lại; overlay dashboard dùng ngay.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
