"""Trợ lý AI xem & chuẩn hoá map trong Nav2 tool chỉnh bản đồ (ADR-036) — phần thuần numpy/OpenCV, không Qt/ROS.

* ``map_stats``: số liệu khách quan về map SLAM (kích thước, nhiễu, khe tường, độ lệch tường, túi chưa biết, răng cưa)
  để LLM nhỏ (bonsai-2) không phải "đoán" từ ảnh.
* ``params_from_ai``: JSON thông số AI đề xuất ⇒ ``CleanupParams`` KẸP đúng phạm vi các ô nhập của tool chỉnh bản đồ.
AI chỉ đề xuất; tool chỉnh bản đồ chạy "Xem trước" và người dùng bấm Áp dụng/Lưu (bản gốc giữ nguyên).
"""
from __future__ import annotations

import json
import math
import re
from dataclasses import asdict

import cv2
import numpy as np

from .map_cleanup import FREE, OCCUPIED, UNKNOWN, CleanupParams, dominant_wall_angle, wall_segments

# Phạm vi = khoảng thông số làm sạch map dùng trong dashboard.
PARAM_LIMITS = {
    "min_speck_cm2": (0.0, 5000.0),
    "gap_close_cm": (0.0, 100.0),
    "angle_tol_deg": (1.0, 20.0),
    "wall_thickness_cm": (0.0, 50.0),
    "fill_unknown_m2": (0.0, 20.0),
    "free_speck_m2": (0.0, 20.0),
}


def map_stats(classes: np.ndarray, resolution: float) -> dict:
    """Số liệu map (ô FREE/UNKNOWN/OCCUPIED). Đơn vị mét/m²/cm để LLM đọc trực tiếp."""
    c = np.asarray(classes, dtype=np.uint8)
    res = float(resolution)
    cell_m2 = res * res
    h, w = c.shape
    free = c == FREE
    occ = c == OCCUPIED
    stats: dict = {
        "size_m": [round(w * res, 2), round(h * res, 2)],
        "resolution_m": res,
        "free_m2": round(float(free.sum()) * cell_m2, 2),
        "occupied_m2": round(float(occ.sum()) * cell_m2, 2),
    }
    # đốm vật cản nhỏ (< 100 cm²) — nhiễu LiDAR / người đi qua
    n, _labels, st, _ = cv2.connectedComponentsWithStats(occ.astype(np.uint8), connectivity=8)
    areas_cm2 = st[1:, cv2.CC_STAT_AREA] * cell_m2 * 1e4 if n > 1 else np.zeros(0)
    stats["obstacle_blobs"] = int(n - 1)
    stats["small_specks"] = int(np.count_nonzero(areas_cm2 < 100.0))
    # khe tường ≤ 15 cm: ô KHÔNG phải vật cản có vật cản ở CẢ HAI phía đối diện (trái+phải hoặc trên+dưới) trong k ô.
    # Góc lõm chữ L chỉ có vật cản ở hai phía vuông góc ⇒ không bị đếm; tường kín một vòng vẫn đếm được khe.
    k = max(1, int(round(0.15 / res)))
    o = occ.astype(np.uint8)
    line_h = np.ones((1, k + 1), np.uint8)
    line_v = np.ones((k + 1, 1), np.uint8)
    left = cv2.dilate(o, line_h, anchor=(k, 0)) > 0          # có vật cản trong k ô bên trái
    right = cv2.dilate(o, line_h, anchor=(0, 0)) > 0
    up = cv2.dilate(o, line_v, anchor=(0, k)) > 0
    down = cv2.dilate(o, line_v, anchor=(0, 0)) > 0
    between = ((left & right) | (up & down)) & free        # khe thật cho vùng trống lọt qua (hốc trong tường dày không tính)
    n_g, _lab, st_g, _ = cv2.connectedComponentsWithStats(between.astype(np.uint8), connectivity=8)
    # khe thật là dải hẹp (≤ 2k ô theo một chiều); vùng rộng (hành lang hẹp giữa 2 tường) bỏ qua
    min_area = max(1, int(round(0.04 / res)) ** 2)          # bỏ răng cưa vài ô ở map 1 cm (≥ ~4×4 cm)
    gaps = sum(1 for i in range(1, n_g) if min(st_g[i, cv2.CC_STAT_WIDTH], st_g[i, cv2.CC_STAT_HEIGHT]) <= 2 * k + 2
               and min_area <= st_g[i, cv2.CC_STAT_AREA] <= (2 * k + 2) ** 2)
    stats["wall_gaps_le_15cm"] = gaps
    # hướng tường chính + độ lệch các đoạn
    segs = wall_segments(occ, max(3, int(round(0.4 / res))))
    base = dominant_wall_angle(segs)
    stats["wall_segments"] = int(len(segs))
    stats["dominant_wall_angle_deg"] = None if base is None else round(float(base), 1)
    if base is not None and len(segs):
        dev = []
        for ang in np.asarray(segs)[:, 4]:
            d = (float(ang) - base) % 90.0
            dev.append(min(d, 90.0 - d))
        stats["wall_deviation_deg_median"] = round(float(np.median(dev)), 1)
        stats["walls_off_axis_le_5deg"] = int(sum(0.5 < d <= 5.0 for d in dev))
    # túi "chưa biết" kín bên trong vùng trống (lỗ trong bản đồ)
    unk = (c == UNKNOWN).astype(np.uint8)
    n_u, lab_u, st_u, _ = cv2.connectedComponentsWithStats(unk, connectivity=4)
    border = set(np.unique(np.concatenate([lab_u[0], lab_u[-1], lab_u[:, 0], lab_u[:, -1]])).tolist())
    holes = [st_u[i, cv2.CC_STAT_AREA] * cell_m2 for i in range(1, n_u) if i not in border]
    stats["unknown_holes"] = len(holes)
    stats["unknown_holes_m2"] = round(float(sum(holes)), 2)
    # răng cưa viền tường: chu vi / (chu vi bao lồi) của các khối vật cản lớn
    contours, _ = cv2.findContours(occ.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    ratios = [cv2.arcLength(ct, True) / max(1e-6, cv2.arcLength(cv2.convexHull(ct), True))
              for ct in contours if cv2.contourArea(ct) * cell_m2 > 0.02]
    stats["edge_roughness"] = round(float(np.median(ratios)), 2) if ratios else None
    return stats


def stats_text(stats: dict) -> str:
    """Câu tóm tắt tiếng Việt cho prompt / hiển thị."""
    parts = [f"Map {stats['size_m'][0]}×{stats['size_m'][1]} m (ô {stats['resolution_m'] * 100:.0f} cm), "
             f"trống {stats['free_m2']} m²"]
    parts.append(f"{stats['small_specks']} đốm nhiễu nhỏ (< 100 cm²) trên {stats['obstacle_blobs']} khối vật cản")
    parts.append(f"{stats['wall_gaps_le_15cm']} chỗ hở hẹp ≤ 15 cm kẹp giữa hai vật cản (bước 'Nối khe' sẽ lấp)")
    if stats.get("dominant_wall_angle_deg") is not None:
        parts.append(f"hướng tường chính {stats['dominant_wall_angle_deg']}°, {stats['wall_segments']} đoạn tường, "
                     f"lệch trung vị {stats.get('wall_deviation_deg_median', 0)}°, "
                     f"{stats.get('walls_off_axis_le_5deg', 0)} đoạn lệch nhẹ (nắn được)")
    parts.append(f"{stats['unknown_holes']} lỗ chưa biết bên trong ({stats['unknown_holes_m2']} m²)")
    if stats.get("edge_roughness") is not None:
        parts.append(f"độ răng cưa viền {stats['edge_roughness']} (1.0 = phẳng)")
    return "; ".join(parts) + "."


def current_params_dict(params: CleanupParams) -> dict:
    d = asdict(params)
    d["free_speck_m2"] = d.pop("free_speck_cm2") / 10000.0
    return d


def _clamp(name: str, value) -> float | None:
    try:
        v = float(value)
    except (TypeError, ValueError):
        return None
    if not math.isfinite(v):
        return None
    lo, hi = PARAM_LIMITS[name]
    return min(hi, max(lo, v))


def params_from_ai(data: dict | None, base: CleanupParams | None = None) -> tuple[CleanupParams, list[str]]:
    """Gộp đề xuất AI vào thông số hiện tại; khoá thiếu/sai ⇒ giữ giá trị cũ. Trả (params, ghi chú)."""
    p = CleanupParams(**asdict(base)) if base is not None else CleanupParams()
    notes: list[str] = []
    data = data or {}
    for name in ("min_speck_cm2", "gap_close_cm", "angle_tol_deg", "wall_thickness_cm", "fill_unknown_m2"):
        if name in data:
            v = _clamp(name, data[name])
            if v is None:
                notes.append(f"bỏ {name} không hợp lệ")
                continue
            if v != float(data[name]):
                notes.append(f"{name} kẹp về {v:g}")
            setattr(p, name, v)
    if "free_speck_m2" in data:
        v = _clamp("free_speck_m2", data["free_speck_m2"])
        if v is not None:
            p.free_speck_cm2 = v * 10000.0
    if "straighten" in data:
        p.straighten = bool(data["straighten"]) if not isinstance(data["straighten"], str) else \
            data["straighten"].strip().lower() in ("1", "true", "yes", "có", "co")
    return p, notes


def parse_ai_reply(text: str) -> dict:
    """Lấy JSON đầu tiên trong câu trả lời LLM: {"comment": str, "params": {...}}. Không có ⇒ chỉ nhận xét."""
    text = str(text or "")
    m = re.search(r"\{.*\}", text, re.S)
    if m:
        try:
            data = json.loads(m.group(0))
            if isinstance(data, dict):
                params = data.get("params") if isinstance(data.get("params"), dict) else {
                    k: v for k, v in data.items() if k in PARAM_LIMITS or k == "straighten"}
                return {"comment": str(data.get("comment") or data.get("say") or "").strip(), "params": params}
        except json.JSONDecodeError:
            pass
    return {"comment": text.strip(), "params": {}}
