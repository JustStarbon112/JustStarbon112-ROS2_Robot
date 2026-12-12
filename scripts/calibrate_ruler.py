#!/usr/bin/env python3
"""Kiểm/hiệu chuẩn camera + LiDAR bằng THƯỚC trên sàn (2026-11-18) — chỉ ĐO, không sửa file hiệu chuẩn.

Chuẩn bị: thước thẳng trên sàn, vạch 0 = MẶT KÍNH camera (x = 0.1806 m trong base_link), thùng đặt giữa trục robot,
mặt trước thùng vuông góc thước ở vạch ``d``; robot đứng yên; app.py đang chạy với MECANUM_CAMERA_3D=1.

    ~/.venvs/mecanum_ai/bin/python scripts/calibrate_ruler.py 1.5          # đo ở vạch 1.5 m
    ~/.venvs/mecanum_ai/bin/python scripts/calibrate_ruler.py 2.0

Kết quả: (1) LiDAR: khoảng cách đo vs thật (mặt thùng x = 0.1806 + d); (2) ngang: mép thùng trên ảnh vs mép thùng LiDAR chiếu vào ảnh
⇒ lệch px ⇒ lệch yaw; (3) camera 3D: độ sâu mặt thùng theo hàng ảnh vs thật. Ghi thêm một bản ghi vào
~/.config/mecanum_robot/ruler_calibration.yaml (để gộp nhiều khoảng cách) + ảnh kiểm tra ruler_<d>m.jpg cạnh file đó.
"""
from __future__ import annotations

import argparse
import math
import sys
from datetime import datetime
from pathlib import Path

import numpy as np
import yaml

REPO = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(REPO / "src" / "mecanum_ai"), str(REPO / "src" / "mecanum_robot"), str(REPO / "scripts")]

import cv2  # noqa: E402

from calibrate_depth_rows import CFG, grab  # noqa: E402
from mecanum_ai.depth_3d_node import DepthModel  # noqa: E402
from mecanum_ai.depth_scale import (RowGain, apply_range_offset, fit_frame, lidar_anchors, pixel_rays,  # noqa: E402
                                    sample_map)
from mecanum_ai.geometry import frame_transforms  # noqa: E402
from mecanum_robot.camera_lidar_autocal import DEFAULT_LASER_IN_BASE_XYZ, user_calibration_dir  # noqa: E402
from mecanum_robot.camera_lidar_fusion import load_calibration, load_extrinsic, scan_to_laser_points  # noqa: E402

LENS_X = 0.1806                      # mặt kính camera trong base_link (ADR-018)
LASER_X = DEFAULT_LASER_IN_BASE_XYZ[0]


def box_points(pts_base: np.ndarray, x_face: float, tol: float = 0.12) -> np.ndarray:
    """Điểm LiDAR (base) trên mặt thùng: gần x_face và thuộc cụm liền quanh trục robot (y ≈ 0)."""
    near = pts_base[np.abs(pts_base[:, 0] - x_face) < tol]
    if near.size == 0:
        return near
    near = near[np.argsort(near[:, 1])]
    center = int(np.argmin(np.abs(near[:, 1])))
    lo = hi = center
    while lo > 0 and near[lo, 1] - near[lo - 1, 1] < 0.05:
        lo -= 1
    while hi < len(near) - 1 and near[hi + 1, 1] - near[hi, 1] < 0.05:
        hi += 1
    return near[lo:hi + 1]


def project(points_base: np.ndarray, T_base_opt: np.ndarray, K: np.ndarray) -> np.ndarray:
    T = np.linalg.inv(T_base_opt)
    opt = (T[:3, :3] @ points_base.T + T[:3, 3:4]).T
    return np.column_stack([K[0, 0] * opt[:, 0] / opt[:, 2] + K[0, 2], K[1, 1] * opt[:, 1] / opt[:, 2] + K[1, 2]])


def image_box_edges(gray_full: np.ndarray, v_row: float, u_center: float, band: int = 6) -> tuple[float, float] | None:
    """Mép trái/phải vùng TỐI (thùng đen) quanh u_center trên dải hàng v_row ± band (ảnh gốc 640×480)."""
    h, w = gray_full.shape
    r0, r1 = max(0, int(v_row) - band), min(h, int(v_row) + band + 1)
    prof = cv2.GaussianBlur(gray_full[r0:r1].astype(np.float32), (5, 5), 0).mean(axis=0)
    c = int(np.clip(u_center, 0, w - 1))
    inside = float(np.median(prof[max(0, c - 8):c + 9]))
    outside = float(np.percentile(prof, 75))
    if outside - inside < 15:                         # không đủ tương phản (nền cũng tối)
        return None
    thr = (inside + outside) / 2
    left = c
    while left > 0 and prof[left] < thr:
        left -= 1
    right = c
    while right < w - 1 and prof[right] < thr:
        right += 1
    return float(left), float(right)


def box_rect(gray: np.ndarray) -> dict | None:
    """Khung thùng TỐI trên ảnh 640×480: thành phần tối lớn nhất chồng lên vùng giữa-dưới ảnh ⇒ mép trên/dưới (trung vị
    các cột giữa thùng) và mép trái/phải (ở hàng giữa thùng)."""
    blur = cv2.GaussianBlur(gray, (5, 5), 0)
    _t, dark = cv2.threshold(blur, 0, 255, cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU)
    dark = cv2.morphologyEx(dark, cv2.MORPH_OPEN, np.ones((7, 7), np.uint8))
    n, lab, stats, _c = cv2.connectedComponentsWithStats(dark)
    h, w = gray.shape
    best, score = None, 0
    for i in range(1, n):
        x, y, bw, bh, area = stats[i]
        overlap = int((lab[h // 2:h - 10, w // 3: 2 * w // 3] == i).sum())
        if overlap > score and area > 2000:
            best, score = i, overlap
    if best is None:
        return None
    mask = lab == best
    x, y, bw, bh, _a = stats[best]
    # Mép trên: hàng tối đầu tiên ở nửa giữa thành phần. Bề ngang: cột tối LIỀN KHỐI ngay dưới mép trên (40 px) — tránh dính
    # sàn tối/dây cáp phía dưới (gặp ở 2 m: thành phần kéo tới mép phải ảnh).
    mid_cols = np.arange(x + bw // 4, x + 3 * bw // 4)
    v_top = float(np.median([np.argmax(mask[:, c]) for c in mid_cols if mask[:, c].any()]))
    band = mask[int(v_top) + 3:int(v_top) + 43]
    solid = np.where(band.mean(axis=0) > 0.9)[0]
    if solid.size == 0:
        return None
    centre = int(np.median(solid))
    left = right = centre
    while left - 1 >= 0 and band[:, left - 1].mean() > 0.9:
        left -= 1
    while right + 1 < w and band[:, right + 1].mean() > 0.9:
        right += 1
    # Mép dưới: chuyển TỐI → SÁNG mạnh nhất theo chiều dọc ở các cột giữa thùng (thùng đen → sàn sáng); bóng sàn tối
    # dưới thùng làm mặt nạ Otsu kéo dài tới đáy ảnh (gặp ở 2 m) nên không dùng mặt nạ cho mép dưới.
    prof = gray[:, left + (right - left) // 4: right - (right - left) // 4].astype(np.float32).mean(axis=1)
    prof = cv2.GaussianBlur(prof.reshape(-1, 1), (1, 5), 0).ravel()
    lo = int(v_top) + 40
    diff = prof[lo + 6:] - prof[lo:-6] if h - lo > 12 else np.zeros(1)        # bước 6 px: mép bị nhoè 4–6 px
    k = int(np.argmax(diff)) if diff.size else 0
    inside = float(np.median(prof[int(v_top) + 5:int(v_top) + 40]))
    after = float(prof[lo + k + 6: lo + k + 20].max()) if diff.size and lo + k + 7 < h else 0.0
    if diff.size and diff[k] > 25 and after - inside > 35:
        v_bot, touches = float(lo + k + 3), False
    else:
        v_bot, touches = float(h - 1), True
    return {"u_left": float(left), "u_right": float(right), "v_top": v_top, "v_bot": v_bot, "touches_bottom": touches}


def solve(records: list, box_h: float, W: int, H: int, K0: np.ndarray, xyz, rpy0, apply: bool, udir: Path,
          box_w: float | None = None) -> int:
    """Giải f, pitch, yaw sao cho khung thùng (biết vị trí từ thước + mép LiDAR, cao box_h) chiếu khớp ảnh ở mọi khoảng cách."""
    from scipy.optimize import least_squares
    from mecanum_ai.geometry import frame_transforms
    recs = [r for r in records if r.get("box_px") and r.get("lidar_y_edges")]
    if not recs:
        print("Chưa có bản ghi khung thùng — chạy đo ở từng khoảng cách trước.")
        return 2
    base_z = -0.065                                  # sàn trong base_link (base_link cao 65 mm)

    def residuals(p):
        f, pitch, yaw = p
        K = np.array([[f, 0, K0[0, 2]], [0, f, K0[1, 2]], [0, 0, 1.0]])
        T_base_opt, _ = frame_transforms(xyz, (rpy0[0], pitch, yaw))
        res = []
        for r in recs:
            x = LENS_X + r["ruler_m"]
            yl, yr = r["lidar_y_edges"]
            ym = (yl + yr) / 2
            bw = r.get("box_width_m") or box_w
            if bw:                       # bề rộng đo bằng thước chính xác hơn mép LiDAR (lượng tử 1°)
                yl, yr = ym - bw / 2, ym + bw / 2
            b = r["box_px"]
            pts = np.array([[x, ym, base_z + box_h], [x, yl, base_z + box_h / 2], [x, yr, base_z + box_h / 2]]
                           + ([] if b["touches_bottom"] else [[x, ym, base_z]]))
            uv = project(pts, T_base_opt, K)
            res += [uv[0, 1] - b["v_top"], min(uv[1:3, 0]) - b["u_left"], max(uv[1:3, 0]) - b["u_right"]]
            if not b["touches_bottom"]:
                res.append(uv[3, 1] - b["v_bot"])
        return np.asarray(res)

    n_eq = sum(3 + (0 if r["box_px"]["touches_bottom"] else 1) for r in recs)
    if n_eq < 6:
        print(f"CẢNH BÁO: mới {n_eq} phương trình cho 3 ẩn — kết quả chưa tin cậy; đo thêm khoảng cách khác (vd. 2.0 m).")
    p0 = np.array([K0[0, 0], rpy0[1], rpy0[2]])
    before = residuals(p0)
    sol = least_squares(residuals, p0, x_scale=[100.0, 0.05, 0.05])
    f, pitch, yaw = sol.x
    print(f"Bản ghi dùng: {[r['ruler_m'] for r in recs]} m; {len(before)} phương trình")
    print(f"Hiện tại: f {K0[0, 0]:.1f} px, pitch {math.degrees(rpy0[1]):+.2f}°, yaw {math.degrees(rpy0[2]):+.2f}° ⇒ sai lệch RMS "
          f"{np.sqrt(np.mean(before ** 2)):.1f} px")
    print(f"Giải ra : f {f:.1f} px (HFOV {math.degrees(2 * math.atan(W / 2 / f)):.1f}°), pitch {math.degrees(pitch):+.2f}°, "
          f"yaw {math.degrees(yaw):+.2f}° ⇒ RMS {np.sqrt(np.mean(sol.fun ** 2)):.1f} px; từng phần: {np.round(sol.fun, 1).tolist()}")
    if not apply:
        print("Chưa ghi (thêm --apply để ghi; file cũ được sao lưu .bak-<giờ>).")
        return 0
    stamp = datetime.now().strftime("%Y%m%d-%H%M%S")
    for name in ("camera_intrinsics.yaml", "camera_lidar_extrinsics.yaml"):
        src = udir / name
        (udir / f"{name}.bak-{stamp}").write_text(src.read_text(encoding="utf-8"), encoding="utf-8")
    intr = yaml.safe_load((udir / "camera_intrinsics.yaml").read_text())
    intr["camera_matrix"] = [[round(float(f), 3), 0.0, float(K0[0, 2])], [0.0, round(float(f), 3), float(K0[1, 2])], [0.0, 0.0, 1.0]]
    intr["calibration_method"] = "ruler_box"
    intr["calibration_poses"] = len(recs)
    (udir / "camera_intrinsics.yaml").write_text(
        f"# {datetime.now():%Y-%m-%d %H:%M} scripts/calibrate_ruler.py --solve: thùng {box_h * 100:.1f} cm ở "
        f"{[r['ruler_m'] for r in recs]} m (thước, vạch 0 = mặt kính). Do not hand-edit.\n"
        + yaml.safe_dump(intr, sort_keys=False, allow_unicode=True), encoding="utf-8")
    extr_path = udir / "camera_lidar_extrinsics.yaml"
    extr = yaml.safe_load(extr_path.read_text())
    extr["camera_pose_base_link"]["rpy_rad"] = [float(rpy0[0]), round(float(pitch), 5), round(float(yaw), 5)]
    extr_path.write_text(
        f"# {datetime.now():%Y-%m-%d %H:%M} pitch/yaw từ scripts/calibrate_ruler.py --solve (bản cũ: .bak-{stamp}).\n"
        + yaml.safe_dump(extr, sort_keys=False, allow_unicode=True), encoding="utf-8")
    print(f"Đã ghi f vào camera_intrinsics.yaml và pitch/yaw vào camera_lidar_extrinsics.yaml (sao lưu .bak-{stamp}). "
          "Overlay + depth_3d tự nạp lại; RViz/URDF đọc lại khi mở app lần sau.")
    return 0


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("ruler_m", type=float, help="vạch thước của MẶT TRƯỚC thùng (m), vạch 0 = mặt kính camera")
    ap.add_argument("--frames", type=int, default=12)
    ap.add_argument("--snapshot", default=CFG["snapshot_url"])
    ap.add_argument("--box-height", type=float, default=0.375, help="chiều cao thùng từ sàn tới mép trên (m)")
    ap.add_argument("--box-width", type=float, default=None, help="bề rộng mặt thùng đo bằng thước (m)")
    ap.add_argument("--solve", action="store_true", help="giải f/pitch/yaw từ mọi bản ghi đã đo (không đo mới)")
    ap.add_argument("--apply", action="store_true", help="cùng --solve: ghi kết quả (có sao lưu)")
    a = ap.parse_args(argv)
    udir = user_calibration_dir()
    W, H, K, _D, _ = load_calibration(str(udir / "camera_intrinsics.yaml"))
    xyz, rpy = load_extrinsic(str(udir / "camera_lidar_extrinsics.yaml"))
    T_base_opt, T_opt_laser = frame_transforms(xyz, rpy)
    T_base_laser = T_base_opt @ T_opt_laser
    if a.solve:
        recs = (yaml.safe_load((udir / "ruler_calibration.yaml").read_text()) or {}).get("records", []) \
            if (udir / "ruler_calibration.yaml").is_file() else []
        return solve(recs, a.box_height, W, H, K, xyz, rpy, a.apply, udir, a.box_width)
    m = CFG["model"]
    model = DepthModel(m["path"], int(m["input_width"]), int(m["input_height"]), True, 4)
    offset = float(CFG.get("lidar_range_offset_m", 0.0))
    gain_file = udir / "depth_row_gain.yaml"
    gain = RowGain.from_dict(yaml.safe_load(gain_file.read_text()) or {}) if gain_file.is_file() else None
    x_face = LENS_X + a.ruler_m
    true_lidar = x_face - LASER_X
    print(f"Thùng ở vạch {a.ruler_m:.3f} m ⇒ mặt thùng x_base {x_face:.3f} m; LiDAR thật {true_lidar:.3f} m; "
          f"camera {x_face - T_base_opt[0, 3]:.3f} m. Bù LiDAR hiện tại {offset * 100:.1f} cm; yaw {math.degrees(rpy[2]):.2f}°.")

    raw_r, edge_du, depth_err, rows_err, n_box = [], [], [], {}, []
    rects, y_edges = [], []
    last_vis = None
    prior = None
    for k, (scan, img) in enumerate(grab(a.frames, a.snapshot)):
        laser = scan_to_laser_points(scan)                         # chưa bù offset
        base = (T_base_laser[:3, :3] @ laser.T).T + T_base_laser[:3, 3]
        bp = box_points(base, x_face)
        if len(bp) < 3:
            print(f"  khung {k}: LiDAR không thấy thùng gần {x_face:.2f} m (thùng đen hấp thụ laser?)")
            continue
        n_box.append(len(bp))
        # mép thật nằm giữa tia cuối trúng thùng và tia kế tiếp trượt ra ngoài ⇒ nới nửa bước tia mỗi bên
        half = 0.5 * float(np.median(np.hypot(bp[:, 0] - LASER_X, bp[:, 1]))) * float(scan["angle_increment"])
        y_edges.append((float(bp[:, 1].min()) - half, float(bp[:, 1].max()) + half))
        centre = bp[np.abs(bp[:, 1]) < 0.06] if (np.abs(bp[:, 1]) < 0.06).sum() >= 2 else bp
        raw_r.append(float(np.median(np.hypot(centre[:, 0] - LASER_X, centre[:, 1]))))
        # ---- ngang: mép thùng LiDAR chiếu vào ảnh vs mép vùng tối trên ảnh
        full = cv2.resize(img, (W, H), interpolation=cv2.INTER_LINEAR)
        gray = cv2.cvtColor(full, cv2.COLOR_BGR2GRAY)
        rect = box_rect(gray)
        if rect:
            rects.append(rect)
            # (2) dùng khung thùng (không dò mép ở hàng LiDAR — logo sáng giữa thùng làm dò nhầm); mép LiDAR nới nửa bước tia
            half = 0.5 * float(np.median(np.hypot(bp[:, 0] - LASER_X, bp[:, 1]))) * float(scan["angle_increment"])
            mid_z = DEFAULT_LASER_IN_BASE_XYZ[2]
            e2 = np.array([[x_face, bp[0, 1] - half, mid_z], [x_face, bp[-1, 1] + half, mid_z]])
            ul = sorted(project(e2, T_base_opt, K)[:, 0])
            edge_du.append(((rect["u_left"] - ul[0]) + (rect["u_right"] - ul[1])) / 2)
        ends = np.array([[float(np.median(bp[:, 0])), bp[0, 1], DEFAULT_LASER_IN_BASE_XYZ[2]],
                         [float(np.median(bp[:, 0])), bp[-1, 1], DEFAULT_LASER_IN_BASE_XYZ[2]]])
        uv = project(ends, T_base_opt, K)                          # [phải(y nhỏ) , trái(y lớn)]
        u_lidar = sorted(uv[:, 0])
        v_row = float(uv[:, 1].mean())
        edges = (rect["u_left"], rect["u_right"]) if rect else image_box_edges(gray, v_row, float(np.mean(u_lidar)))
        # ---- độ sâu camera 3D
        pts = apply_range_offset(laser, offset)
        dm = model(img)
        u, v, z = lidar_anchors(pts, T_opt_laser, K, W, H)
        fit = fit_frame(dm, u, v, z, K, T_base_opt, W, H, use_floor=False, prior=prior)
        if fit is not None:
            prior = prior or fit
            uc0, uc1 = (edges if edges else (u_lidar[0], u_lidar[1]))
            cols = np.linspace(uc0 + 0.15 * (uc1 - uc0), uc1 - 0.15 * (uc1 - uc0), 12)
            for vv in np.arange(8, H, 16, dtype=float):
                vs = np.full_like(cols, vv)
                Z = fit.depth(sample_map(dm, cols, vs, W, H, window=0))
                if gain is not None:
                    Z = Z * gain(vs, K[1, 2], K[1, 1])
                pb = (T_base_opt[:3, :3] @ (pixel_rays(cols, vs, K) * Z[:, None]).T).T + T_base_opt[:3, 3]
                xe = float(np.median(pb[:, 0]))
                if abs(xe - x_face) < 0.35 * a.ruler_m and 0.0 < np.median(pb[:, 2]) < 0.8:   # hàng nằm trên mặt thùng
                    rows_err.setdefault(int(vv), []).append(xe - x_face)
                    depth_err.append(xe - x_face)
        last_vis = (full.copy(), u_lidar, v_row, edges)
        print(f"  khung {k}: LiDAR {raw_r[-1]:.3f} m ({len(bp)} điểm thùng)"
              + (f", lệch mép ảnh {edge_du[-1]:+.1f} px" if edges else ", không tách được mép thùng trên ảnh")
              + ("" if fit is not None else ", depth fit thất bại"))
    if not raw_r:
        print("Không đo được — kiểm tra thùng có nằm trước robot và app đang chạy.")
        return 2
    lidar = float(np.median(raw_r))
    rec = {"time": datetime.now().strftime("%Y-%m-%d %H:%M"), "ruler_m": a.ruler_m, "true_lidar_m": round(true_lidar, 4),
           "lidar_raw_m": round(lidar, 4), "lidar_err_cm": round(100 * (lidar - true_lidar), 2),
           "lidar_err_with_offset_cm": round(100 * (lidar + offset - true_lidar), 2),
           "lidar_std_cm": round(100 * float(np.std(raw_r)), 2), "box_points": int(np.median(n_box)), "frames": len(raw_r)}
    print(f"\n(1) LiDAR: đo {lidar:.4f} m (σ {rec['lidar_std_cm']} cm) vs thật {true_lidar:.4f} m ⇒ lệch {rec['lidar_err_cm']:+.2f} cm; "
          f"sau bù hiện tại {rec['lidar_err_with_offset_cm']:+.2f} cm")
    if edge_du:
        du = float(np.median(edge_du))
        rec.update(edge_du_px=round(du, 1), yaw_err_deg=round(math.degrees(math.atan2(du, K[0, 0])), 2))
        print(f"(2) Ngang: mép thùng trên ảnh lệch {du:+.1f} px so với LiDAR ⇒ yaw lệch ~{rec['yaw_err_deg']:+.2f}° "
              f"({'+ = ảnh lệch phải' if du > 0 else '− = ảnh lệch trái'})")
    else:
        print("(2) Ngang: không tách được mép thùng trên ảnh (tương phản thấp) — xem ảnh kiểm tra.")
    if depth_err:
        e = np.asarray(depth_err)
        rec.update(depth_err_cm=round(100 * float(np.median(e)), 1), depth_err_pct=round(100 * float(np.median(e)) / float(x_face - T_base_opt[0, 3]), 1),
                   depth_spread_cm=round(100 * float(np.percentile(e, 90) - np.percentile(e, 10)), 1),
                   depth_rows={int(r): round(100 * float(np.median(v)), 1) for r, v in sorted(rows_err.items())})
        print(f"(3) Camera 3D: mặt thùng lệch {rec['depth_err_cm']:+.1f} cm ({rec['depth_err_pct']:+.1f} %), "
              f"độ trải p10–p90 {rec['depth_spread_cm']} cm; theo hàng ảnh (cm): {rec['depth_rows']}")
    else:
        print("(3) Camera 3D: depth fit không thành công ở khoảng cách này.")
    if rects:
        rec["box_px"] = {k: (round(float(np.median([r[k] for r in rects])), 1) if k != "touches_bottom"
                             else bool(any(r[k] for r in rects))) for k in rects[0]}
        rec["box_height_m"] = a.box_height
        if a.box_width:
            rec["box_width_m"] = a.box_width
        print(f"(4) Khung thùng trên ảnh: {rec['box_px']}")
    if y_edges:
        rec["lidar_y_edges"] = [round(float(np.median([e[0] for e in y_edges])), 4),
                                round(float(np.median([e[1] for e in y_edges])), 4)]
    out = udir / "ruler_calibration.yaml"
    data = yaml.safe_load(out.read_text()) if out.is_file() else None
    data = data or {"note": "Đo bằng thước, vạch 0 = mặt kính camera (scripts/calibrate_ruler.py)", "records": []}
    rec = {k: (float(v) if isinstance(v, np.floating) else v) for k, v in rec.items()}   # YAML không ghi được numpy
    data["records"].append(rec)
    out.write_text(yaml.safe_dump(data, sort_keys=False, allow_unicode=True), encoding="utf-8")
    if last_vis:
        vis, u_l, v_r, edges = last_vis
        for uu in u_l:
            cv2.line(vis, (int(uu), int(v_r) - 25), (int(uu), int(v_r) + 25), (0, 0, 255), 2)       # đỏ: mép LiDAR
        if edges:
            for uu in edges:
                cv2.line(vis, (int(uu), int(v_r) - 40), (int(uu), int(v_r) + 40), (0, 255, 0), 1)   # xanh: mép ảnh
        cv2.imwrite(str(udir / f"ruler_{a.ruler_m:.2f}m.jpg"), vis)
    print(f"\nĐã ghi bản ghi vào {out} (+ ảnh kiểm tra ruler_{a.ruler_m:.2f}m.jpg). KHÔNG sửa file hiệu chuẩn nào.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
