"""ADR-051: vector hoá tường occupancy map ⇒ đường biên THẲNG, SẮC, dày đều (như ảnh Nav2 virtual layer).

Raster SLAM sau khi gộp/làm mảnh vẫn răng cưa và có gai (nhánh khung xương). Module này:

1. Tách tường mảnh khỏi khối đặc (lõi dày > ``solid_m`` — đồ đạc, cột): khối đặc giữ NGUYÊN.
2. Khung xương tường ⇒ tỉa gai < ``spur_m`` ⇒ dò thành polyline giữa các điểm mút/ngã ba.
3. ``approxPolyDP`` sai số ``epsilon_m`` ⇒ đoạn thẳng (giữ góc thật, KHÔNG ép 0/45/90°).
4. Vẽ lại bằng ``cv2.polylines`` với độ dày = trung vị độ dày tường đo được (kẹp ``min``–``max``).
5. Ô tường cũ bị bỏ: phía vùng chưa biết ⇒ CHƯA BIẾT, phía vùng trống ⇒ TRỐNG; nếu nét mới để hở (vùng trống chạm chưa biết mới)
   ⇒ trả lại đúng các ô tường cũ ở chỗ hở. Không đổi kích thước ảnh, không đụng origin.

Thuần numpy/OpenCV, tất định ⇒ test được.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import cv2
import numpy as np

FREE, UNKNOWN, OCCUPIED = 0, 1, 2
MIN_SNAP_M = 0.10  # hằng số chung cho snap cạnh dài; chưa kiểm chứng robot
_N8 = ((-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1))


@dataclass(frozen=True)
class VectorizeParams:
    epsilon_m: float = 0.03         # sai số tối đa khi thay đường gấp khúc bằng đoạn thẳng
    spur_m: float = 0.12            # gai khung xương ngắn hơn ⇒ bỏ
    min_wall_m: float = 0.20        # polyline ngắn hơn (sau tỉa) ⇒ giữ raster gốc (không vẽ lại)
    solid_m: float = 0.25           # lõi dày hơn ⇒ khối đặc, giữ nguyên
    min_thickness_m: float = 0.0125  # 1 px ở 0.0125 m/px — cho phép tường mảnh
    max_thickness_m: float = 0.0375  # 3 px ở 0.0125 m/px — không phình tường
    snap_deg: float = 3.0           # bắt góc 0/45/90/135° nếu lệch trong dung sai
    min_segment_m: float = 0.04     # đoạn quá ngắn chỉ là gai/răng cưa ⇒ không vẽ
    merge_join_px: float = 6.0
    merge_angle_deg: float = 10.0
    contour_dilate_px: int = 2       # legacy, giữ tương thích; ưu tiên contour_dilate_m
    contour_dilate_m: float | None = None  # độ đẩy biên theo mét; None ⇒ dùng contour_dilate_px
    object_min_area_m2: float = 0.0  # pipeline đã xoá đốm; giữ mọi component không phải tường bao
    object_min_thickness_m: float = 0.0


def _thin(mask: np.ndarray) -> np.ndarray:
    img = mask.astype(np.uint8) * 255
    if hasattr(cv2, "ximgproc"):
        return cv2.ximgproc.thinning(img) > 0
    from .map_cleanup import _thin as fallback
    return fallback(mask) > 0


def _prune(skeleton: np.ndarray, length: int) -> np.ndarray:
    from .costmap_texture import prune_spurs
    return prune_spurs(skeleton, max(0, int(length))) if length > 0 else skeleton


def trace_polylines(skeleton: np.ndarray) -> list[np.ndarray]:
    """Khung xương 8-liên thông ⇒ danh sách polyline (mảng N×2 theo (cột, hàng)) giữa các nút (mút / ngã ba) + vòng kín."""
    sk = skeleton.astype(bool)
    h, w = sk.shape
    deg = cv2.filter2D(sk.astype(np.uint8), -1, np.ones((3, 3), np.float32), borderType=cv2.BORDER_CONSTANT) - sk
    deg = np.where(sk, deg, 0)

    def neighbours(r, c):
        for dr, dc in _N8:
            rr, cc = r + dr, c + dc
            if 0 <= rr < h and 0 <= cc < w and sk[rr, cc]:
                yield rr, cc

    nodes = {(int(r), int(c)) for r, c in zip(*np.nonzero(sk & (deg != 2)))}
    used = set()                       # cạnh (a, b) đã đi
    lines: list[np.ndarray] = []
    visited = np.zeros_like(sk)

    def walk(start, nxt):
        path = [start, nxt]
        used.add((start, nxt)); used.add((nxt, start))
        prev, cur = start, nxt
        while cur not in nodes:
            visited[cur] = True
            step = None
            for nb in neighbours(*cur):
                if nb != prev and (cur, nb) not in used and nb not in path[-3:]:
                    step = nb
                    break
            if step is None:
                break
            used.add((cur, step)); used.add((step, cur))
            path.append(step)
            prev, cur = cur, step
            if cur == start:
                break
        return path

    for node in sorted(nodes):
        visited[node] = True
        for nb in neighbours(*node):
            if (node, nb) in used:
                continue
            path = walk(node, nb)
            if len(path) >= 2:
                lines.append(np.array([(c, r) for r, c in path], dtype=np.int32))
    # vòng kín không có nút (tường bao một khối)
    for r, c in zip(*np.nonzero(sk & ~visited)):
        if visited[r, c]:
            continue
        start = (int(r), int(c))
        visited[start] = True
        nb = next(neighbours(*start), None)
        if nb is None:
            continue
        path = walk(start, nb)
        if len(path) >= 3:
            lines.append(np.array([(c, r) for r, c in path], dtype=np.int32))
    return lines


def _direction(a: np.ndarray, b: np.ndarray) -> np.ndarray:
    v = (b - a).astype(np.float64)
    n = float(np.hypot(*v))
    return v / n if n > 1e-9 else v


def merge_collinear(lines: list[np.ndarray], join_px: float = 3.0, angle_deg: float = 12.0, look: int = 6) -> list[np.ndarray]:
    """Nối các polyline có đầu mút gần nhau (≤ ``join_px``) và cùng hướng (≤ ``angle_deg``): khung xương tường răng cưa bị ngã ba giả
    cắt vụn ⇒ ghép lại thành một mạch trước khi approxPolyDP ⇒ một đoạn thẳng thay vì nhiều đoạn lệch nhau 1 ô.
    Tra đầu mút bằng bảng băm theo ô lưới ⇒ gần tuyến tính theo số polyline."""
    pool = {k: np.asarray(l, dtype=np.int32) for k, l in enumerate(lines) if len(l) >= 2}
    cos_tol = float(np.cos(np.radians(angle_deg)))
    cell = max(1, int(np.ceil(join_px)))
    index: dict = {}

    def key(pt):
        return (int(pt[0]) // cell, int(pt[1]) // cell)

    def add(k):
        for end in (0, -1):
            index.setdefault(key(pool[k][end]), set()).add(k)

    def remove(k):
        for end in (0, -1):
            index.get(key(pool[k][end]), set()).discard(k)

    for k in pool:
        add(k)

    def direction_out(line, at_end):
        # hướng đi RA khỏi đầu mút
        if at_end:
            return _direction(line[max(0, len(line) - 1 - look)], line[-1])
        return _direction(line[min(len(line) - 1, look)], line[0])

    queue = list(pool.keys())
    while queue:
        k = queue.pop()
        if k not in pool:
            continue
        merged = False
        for at_end in (True, False):
            a = pool[k]
            pt = a[-1] if at_end else a[0]
            da = direction_out(a, at_end)
            cx, cy = key(pt)
            cands = set()
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    cands |= index.get((cx + dx, cy + dy), set())
            best = None
            for m in cands:
                if m == k or m not in pool:
                    continue
                b = pool[m]
                for b_start in (True, False):
                    q = b[0] if b_start else b[-1]
                    if float(np.hypot(*(q - pt).astype(float))) > join_px:
                        continue
                    db = -direction_out(b, not b_start)       # hướng đi VÀO b từ đầu mút đó
                    if float(da @ db) >= cos_tol:
                        best = (m, b_start)
                        break
                if best:
                    break
            if best is None:
                continue
            m, b_start = best
            b = pool[m] if b_start else pool[m][::-1]
            remove(k); remove(m)
            body = a if at_end else a[::-1]
            pool[k] = np.vstack([body, b[1:] if np.array_equal(body[-1], b[0]) else b])
            del pool[m]
            add(k)
            queue.append(k)
            merged = True
            break
        if merged:
            continue
    return list(pool.values())


def _snap_direction(direction: np.ndarray, tol_deg: float) -> np.ndarray:
    """Bắt hướng về 0/45/90/135° nếu lệch ≤ ``tol_deg``; giữ nguyên hướng thật nếu ngoài dung sai."""
    if tol_deg <= 0:
        return direction
    angle = math.degrees(math.atan2(float(direction[1]), float(direction[0])))
    best = angle
    best_delta = float("inf")
    for target in (-180.0, -135.0, -90.0, -45.0, 0.0, 45.0, 90.0, 135.0, 180.0):
        delta = abs((angle - target + 180.0) % 360.0 - 180.0)
        if delta < best_delta:
            best, best_delta = target, delta
    if best_delta > tol_deg:
        return direction
    rad = math.radians(best)
    return np.array([math.cos(rad), math.sin(rad)], dtype=np.float64)


def _fit_line_segment(points: np.ndarray, snap_deg: float) -> tuple[np.ndarray, np.ndarray]:
    """Fit đường thẳng bình phương tối thiểu qua tâm các điểm; kéo dài tới hai đầu mút."""
    pts = np.asarray(points, dtype=np.float32).reshape(-1, 1, 2)
    vx, vy, x0, y0 = cv2.fitLine(pts, cv2.DIST_L2, 0, 0.01, 0.01).ravel()
    direction = _snap_direction(np.array([float(vx), float(vy)]), snap_deg)
    origin = np.array([float(x0), float(y0)])
    flat = np.asarray(points, dtype=np.float64)
    t = (flat - origin) @ direction
    a = origin + direction * float(t.min())
    b = origin + direction * float(t.max())
    # Nếu snap làm đổi hướng, chiếu lại hai đầu lên đường mới quanh trung điểm.
    if np.dot(direction, np.array([float(vx), float(vy)])) < 0:
        direction = -direction
    mid = (a + b) / 2.0
    ta = float((a - mid) @ direction)
    tb = float((b - mid) @ direction)
    return mid + direction * ta, mid + direction * tb


def _fit_polyline(points: np.ndarray, eps_px: float, snap_deg: float) -> list[np.ndarray]:
    """RDP + fit line: chia polyline tại điểm lệch nhất rồi fit từng đoạn thẳng.

    Trả danh sách đoạn 2×2 px (cột, hàng), đã làm phẳng răng cưa nhưng vẫn giữ góc thật.
    """
    pts = np.asarray(points, dtype=np.float64)
    if len(pts) < 3:
        return [pts] if len(pts) == 2 else []
    a, b = _fit_line_segment(pts, snap_deg)
    d = b - a
    length = float(np.hypot(*d))
    if length < 1e-9:
        return []
    normal = np.array([-d[1], d[0]]) / length
    deviations = np.abs((pts - a) @ normal)
    index = int(np.argmax(deviations))
    if float(deviations[index]) <= eps_px:
        return [np.vstack([a, b])]
    if index <= 0 or index >= len(pts) - 1:
        index = max(1, min(len(pts) - 2, index))
    left = _fit_polyline(pts[: index + 1], eps_px, snap_deg)
    right = _fit_polyline(pts[index:], eps_px, snap_deg)
    return left + right


def vectorize_walls(classes: np.ndarray, resolution: float,
                    params: VectorizeParams = VectorizeParams()
                    ) -> tuple[np.ndarray, dict, list[np.ndarray]]:
    """Trả (lớp mới, báo cáo, các polyline đã đơn giản hoá theo pixel (cột, hàng))."""
    src = np.asarray(classes, dtype=np.uint8)
    out = src.copy()
    occ = src == OCCUPIED
    eps_px = float(np.clip(params.epsilon_m / float(resolution), 1.5, 3.0)) if resolution > 0 else 2.0
    report = {"walls_vectorized": 0, "segments": 0, "solid_kept": 0, "thickness_m": 0.0,
              "sealed_cells": 0, "epsilon_px": round(eps_px, 2), "snap_deg": params.snap_deg,
              "method": "skeleton", "algorithm": "douglas_peucker+screw"}
    if not occ.any():
        return out, report, []
    res = float(resolution)
    dist = cv2.distanceTransform(occ.astype(np.uint8), cv2.DIST_L2, 5)
    # khối đặc theo TỪNG VÙNG (không theo cả thành phần: tường bao nối với tủ ⇒ cả tường bị coi là đặc)
    core = (2.0 * dist * res > params.solid_m).astype(np.uint8)
    solid = np.zeros_like(occ)
    if core.any():
        r = max(1, int(round(params.solid_m / 2.0 / res)))
        solid = cv2.dilate(core, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * r + 1, 2 * r + 1))).astype(bool) & occ
        report["solid_kept"] = int(cv2.connectedComponents(solid.astype(np.uint8), connectivity=8)[0] - 1)
    walls = occ & ~solid
    if not walls.any():
        return out, report, []
    skeleton = _prune(_thin(walls), int(round(params.spur_m / res)))
    if not skeleton.any():
        return out, report, []
    # độ dày tường đo được = diện tích / chiều dài khung xương
    thickness_m = float(np.clip(walls.sum() / max(1, skeleton.sum()) * res, params.min_thickness_m, params.max_thickness_m))
    t_px = max(1, int(round(thickness_m / res)))
    report["thickness_cells"] = t_px
    drawn = np.zeros(occ.shape, np.uint8)
    simplified: list[np.ndarray] = []
    min_len = params.min_wall_m / res
    min_seg = max(1.0, params.min_segment_m / res)
    for line in merge_collinear(
        trace_polylines(skeleton),
        join_px=params.merge_join_px,
        angle_deg=params.merge_angle_deg,
        look=8,
    ):
        length = float(np.sum(np.hypot(*np.diff(line, axis=0).T))) if len(line) > 1 else 0.0
        if length < min_len:
            continue
        closed = len(line) > 3 and abs(int(line[0][0]) - int(line[-1][0])) <= 1 \
            and abs(int(line[0][1]) - int(line[-1][1])) <= 1
        segments: list[np.ndarray] = []
        if closed:
            approx = cv2.approxPolyDP(line.reshape(-1, 1, 2), eps_px, True).reshape(-1, 2)
            if len(approx) >= 3:
                closed_line = np.vstack([approx, approx[:1]])
                simplified.append(closed_line)
                cv2.polylines(drawn, [approx.reshape(-1, 1, 2)], True, 1, thickness=t_px, lineType=cv2.LINE_8)
                report["segments"] += len(approx)
            continue
        for segment in _fit_polyline(line, eps_px, params.snap_deg):
            span = float(np.hypot(*(segment[1] - segment[0])))
            if span < min_seg:
                continue
            segments.append(segment.astype(np.int32))
        if not segments:
            continue
        simplified.extend(segments)
        for segment in segments:
            cv2.polylines(drawn, [segment.reshape(-1, 1, 2)], False, 1,
                          thickness=t_px, lineType=cv2.LINE_8)
            # Chấm tròn ở hai đầu để góc không hở khi nét chỉ dày 1–3 px.
            for point in (segment[0], segment[1]):
                cv2.circle(drawn, (int(point[0]), int(point[1])), max(1, t_px // 2), 1, -1)
            report["segments"] += 1
    report["walls_vectorized"] = len(simplified)
    report["thickness_m"] = round(thickness_m, 3)
    new_walls = drawn.astype(bool)
    # Ô tường gốc KHÔNG được nét mới đại diện (xa nét mới hơn nửa độ dày + sai số + 1 ô: vật nhỏ, chân bàn, mẩu bị tỉa) ⇒ giữ raster gốc
    # ⇒ vector hoá không bao giờ làm mất vật cản thật.
    if new_walls.any():
        far = cv2.distanceTransform((~new_walls).astype(np.uint8), cv2.DIST_L2, 5) > (t_px / 2.0 + eps_px + 1.5)
    else:
        far = np.ones_like(walls)
    keep_raw = walls & far
    if keep_raw.any():
        # mẩu răng cưa NGOÀI tường (không chạm vùng trống — chỉ giáp chưa biết) không phải vật cản robot gặp ⇒ bỏ (⇒ chưa biết)
        n_k, lab_k = cv2.connectedComponents(keep_raw.astype(np.uint8), connectivity=8)
        touch_free = cv2.dilate((src == FREE).astype(np.uint8), np.ones((3, 3), np.uint8)).astype(bool)
        good = np.unique(lab_k[keep_raw & touch_free])
        keep_raw &= np.isin(lab_k, good[good > 0])
        # giữ cả thành phần của ô đó trong phạm vi xa, không chỉ từng ô lẻ (tránh vụn)
        report["raw_kept_cells"] = int(keep_raw.sum())
    new_occ = new_walls | solid | keep_raw
    removed = occ & ~new_occ
    # ô tường cũ bị bỏ: nối được tới CHƯA BIẾT mà không cắt qua tường mới ⇒ CHƯA BIẾT, còn lại ⇒ TRỐNG
    region = (removed | (src == UNKNOWN)) & ~new_occ
    n, lab = cv2.connectedComponents(region.astype(np.uint8), connectivity=4)
    unknown_labels = np.unique(lab[(src == UNKNOWN) & region])
    to_unknown = removed & np.isin(lab, unknown_labels[unknown_labels > 0])
    out[new_occ] = OCCUPIED
    out[removed & to_unknown] = UNKNOWN
    out[removed & ~to_unknown] = FREE
    # bịt hở: vùng trống mới chạm chưa biết ⇒ trả lại ô tường gốc ở đó
    k3 = np.ones((3, 3), np.uint8)
    before_leak = (src == FREE) & cv2.dilate((src == UNKNOWN).astype(np.uint8), k3).astype(bool)
    for _ in range(4):
        leak = (out == FREE) & cv2.dilate((out == UNKNOWN).astype(np.uint8), k3).astype(bool) & ~before_leak
        if not leak.any():
            break
        fix = occ & (out != OCCUPIED) & cv2.dilate(leak.astype(np.uint8), np.ones((5, 5), np.uint8)).astype(bool)
        if not fix.any():
            out[leak] = OCCUPIED
            report["sealed_cells"] += int(leak.sum())
            break
        out[fix] = OCCUPIED
        report["sealed_cells"] += int(fix.sum())
    return out, report, simplified


def _snap_long_edges(poly: np.ndarray, snap_deg: float, min_len_px: float) -> np.ndarray:
    """Snap các cạnh đủ dài về 0/45/90/135° nếu lệch <= snap_deg; cạnh ngắn giữ nguyên."""
    poly = np.asarray(poly, dtype=float).reshape(-1, 2)
    if len(poly) < 3:
        return poly.astype(int)
    out: list[np.ndarray] = [poly[0].copy()]
    n = len(poly)
    for i in range(n):
        a = out[-1].copy()
        b = poly[(i + 1) % n].copy()
        vec = b - a
        length = float(np.hypot(vec[0], vec[1]))
        if length >= min_len_px:
            snapped = _snap_direction(vec, snap_deg)
            snapped_len = float(np.hypot(snapped[0], snapped[1]))
            if snapped_len > 1e-9 and not np.allclose(snapped, vec / max(length, 1e-9), atol=1e-9):
                b = a + (snapped / snapped_len) * length
        b = np.rint(b)
        if not out or not np.allclose(b, out[-1]):
            out.append(b)
    if len(out) > 2 and np.allclose(out[0], out[-1]):
        out = out[:-1]
    cleaned: list[np.ndarray] = []
    for pt in out:
        if not cleaned or not np.allclose(pt, cleaned[-1]):
            cleaned.append(pt)
    if len(cleaned) < 3:
        return poly.astype(int)
    return np.asarray(cleaned, dtype=int)


def vectorize_walls_contour(classes: np.ndarray, resolution: float,
                            params: VectorizeParams = VectorizeParams()
                            ) -> tuple[np.ndarray, dict, list[np.ndarray]]:
    """Vector hoá theo **biên vùng trống** — cho tường dài, thẳng, dày đều 2–3 px.

    Khác ``vectorize_walls`` (khung xương): lấy contour của vùng FREE rồi
    ``approxPolyDP``. Ưu điểm: không bị gai/răng cưa từ skeleton; nhược điểm:
    chỉ giữ được biên giáp vùng đi được. Vì vậy vật thể đặc (bàn, cột) được giữ
    nguyên theo component ``object_min_*``. Biên được đẩy vào phía tường
    ``contour_dilate_px`` để nét dày không làm hẹp vùng robot đi được.
    """
    src = np.asarray(classes, dtype=np.uint8)
    out = src.copy()
    eps_px = float(np.clip(params.epsilon_m / float(resolution), 1.5, 3.0)) if resolution > 0 else 2.0
    report = {"walls_vectorized": 0, "segments": 0, "thickness_m": 0.0,
              "objects_kept": 0, "sealed_cells": 0, "method": "contour",
              "algorithm": "douglas_peucker", "epsilon_px": round(eps_px, 2),
              "snap_deg": params.snap_deg}
    free = (src == FREE).astype(np.uint8)
    if not free.any():
        return out, report, []
    res = float(resolution)
    t_px = max(1, min(3, int(round(params.max_thickness_m / res))))
    if getattr(params, "contour_dilate_m", None) is not None:
        dil = max(0, int(math.ceil(float(params.contour_dilate_m) / res)))
    else:
        dil = max(0, int(params.contour_dilate_px))
    grown = cv2.dilate(free, np.ones((2 * dil + 1, 2 * dil + 1), np.uint8)) if dil else free
    contours, _ = cv2.findContours(grown, cv2.RETR_CCOMP, cv2.CHAIN_APPROX_NONE)
    min_area_px = max(4.0, 0.015 / (res * res))
    report["thickness_cells"] = t_px
    approx_eps = eps_px
    drawn = np.zeros_like(src, np.uint8)
    simplified: list[np.ndarray] = []
    min_len_px = max(8.0, float(math.ceil(MIN_SNAP_M / res)))
    for contour in contours:
        if cv2.contourArea(contour) < min_area_px:
            continue
        approx = cv2.approxPolyDP(contour, approx_eps, True).reshape(-1, 2)
        if len(approx) < 3:
            continue
        approx = _snap_long_edges(approx, params.snap_deg, min_len_px)
        simplified.append(approx)
        cv2.polylines(drawn, [approx.reshape(-1, 1, 2)], True, OCCUPIED,
                      thickness=t_px, lineType=cv2.LINE_8)
        report["segments"] += len(approx)

    # Vật thể đặc: component đủ dày/diện tích, KHÔNG phải component tường bao quanh cả map.
    occ = (src == OCCUPIED).astype(np.uint8)
    count, labels, stats, _ = cv2.connectedComponentsWithStats(occ, connectivity=8)
    objects = np.zeros_like(occ, bool)
    for label in range(1, count):
        area_m2 = float(stats[label, cv2.CC_STAT_AREA]) * res * res
        mask = (labels == label).astype(np.uint8)
        thickness_m = 2.0 * float(cv2.distanceTransform(mask, cv2.DIST_L2, 5).max()) * res
        bbox = int(stats[label, cv2.CC_STAT_WIDTH]) * int(stats[label, cv2.CC_STAT_HEIGHT])
        if bbox > 0.8 * src.size:
            continue
        if area_m2 >= params.object_min_area_m2 and thickness_m >= params.object_min_thickness_m:
            objects |= labels == label
            report["objects_kept"] += 1

    new_occ = (drawn == OCCUPIED) | objects
    removed = (src == OCCUPIED) & ~new_occ
    out[new_occ] = OCCUPIED
    # Ô tường cũ bị bỏ: nối tới CHƯA BIẾT ⇒ CHƯA BIẾT, còn lại ⇒ TRỐNG.
    region = (removed | (src == UNKNOWN)) & ~new_occ
    _, labels_region = cv2.connectedComponents(region.astype(np.uint8), connectivity=4)
    unknown_labels = np.unique(labels_region[(src == UNKNOWN) & region])
    to_unknown = removed & np.isin(labels_region, unknown_labels[unknown_labels > 0])
    out[removed & to_unknown] = UNKNOWN
    out[removed & ~to_unknown] = FREE

    # Bịt hở: vùng trống mới chạm chưa biết ⇒ trả lại ô tường gốc tại đó.
    k3 = np.ones((3, 3), np.uint8)
    before_leak = (src == FREE) & cv2.dilate((src == UNKNOWN).astype(np.uint8), k3).astype(bool)
    for _ in range(4):
        leak = (out == FREE) & cv2.dilate((out == UNKNOWN).astype(np.uint8), k3).astype(bool) & ~before_leak
        if not leak.any():
            break
        fix = (src == OCCUPIED) & (out != OCCUPIED) & \
            cv2.dilate(leak.astype(np.uint8), np.ones((5, 5), np.uint8)).astype(bool)
        if not fix.any():
            out[leak] = OCCUPIED
            report["sealed_cells"] += int(leak.sum())
            break
        out[fix] = OCCUPIED
        report["sealed_cells"] += int(fix.sum())

    report["walls_vectorized"] = len(simplified)
    report["thickness_m"] = round(t_px * res, 4)
    return out, report, simplified


def _line_mask(shape, line: np.ndarray, thickness: int) -> np.ndarray:
    m = np.zeros(shape, np.uint8)
    cv2.polylines(m, [line.reshape(-1, 1, 2)], False, 1, thickness=thickness, lineType=cv2.LINE_8)
    return m


def trim_outer_shell(classes: np.ndarray, resolution: float, keep_m: float = 0.08) -> tuple[np.ndarray, int]:
    """Bỏ vật cản NGOÀI phòng xa vùng đi được hơn ``keep_m`` (vệt tường đôi do SLAM drift 10–30 cm, tia lọt ra ngoài) ⇒ CHƯA BIẾT.

    "Phòng" = vùng trống liền khối lớn nhất + mọi thứ nó bao quanh (đồ đạc bên trong giữ nguyên). Tường bao sát vùng trống (≤ ``keep_m``)
    giữ nguyên ⇒ không hở. Robot không bao giờ tới được phần bỏ đi (nằm sau tường bao).
    """
    src = np.asarray(classes, dtype=np.uint8)
    free = (src == FREE).astype(np.uint8)
    n, lab, stats, _ = cv2.connectedComponentsWithStats(free, connectivity=4)
    if n <= 1:
        return src.copy(), 0
    main = (lab == 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))).astype(np.uint8)
    contours, _ = cv2.findContours(main, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    room = np.zeros_like(main)
    cv2.drawContours(room, contours, -1, 1, thickness=-1)
    dist = cv2.distanceTransform((1 - main).astype(np.uint8), cv2.DIST_L2, 5) * float(resolution)
    drop = (src == OCCUPIED) & (room == 0) & (dist > keep_m)
    out = src.copy()
    out[drop] = UNKNOWN
    # không được mở lối: vùng trống mới chạm chưa biết ⇒ trả lại các ô vừa bỏ quanh đó
    k3 = np.ones((3, 3), np.uint8)
    before = (src == FREE) & cv2.dilate((src == UNKNOWN).astype(np.uint8), k3).astype(bool)
    for _ in range(4):
        leak = (out == FREE) & cv2.dilate((out == UNKNOWN).astype(np.uint8), k3).astype(bool) & ~before
        if not leak.any():
            break
        back = drop & (out == UNKNOWN) & cv2.dilate(leak.astype(np.uint8), np.ones((7, 7), np.uint8)).astype(bool)
        if not back.any():
            break
        out[back] = OCCUPIED
    return out, int(((src == OCCUPIED) & (out == UNKNOWN)).sum())
