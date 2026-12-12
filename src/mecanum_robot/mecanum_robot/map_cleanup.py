"""Tự động làm sạch occupancy map sau SLAM cho Nav2 tool chỉnh bản đồ (ADR-024) — numpy/OpenCV thuần, không Qt.

Lớp ô: ``FREE`` = 0, ``UNKNOWN`` = 1, ``OCCUPIED`` = 2 (giống phân loại của tool chỉnh bản đồ theo ngưỡng YAML).

Các bước của :func:`auto_clean` (bước nào cũng bật/tắt được qua :class:`CleanupParams`):

1. Xoá đốm vật cản nhỏ (nhiễu LiDAR, người đi qua) → trống/chưa biết theo vùng xung quanh.
2. Nối khe tường hở ≤ ``gap_close_cm`` (đóng hình thái học trên lớp vật cản).
3. Nắn tường thẳng: tìm hướng tường chủ đạo (Hough, theo modulo 90°), đoạn tường lệch ≤ ``angle_tol_deg`` được
   vẽ lại thẳng đúng hướng qua trọng tâm của chính nó; vật cản không phải tường (đồ đạc, tường cong) giữ nguyên.
4. Độ dày tường TỐI THIỂU đều (khung xương → giãn ``wall_thickness_cm``). Không bao giờ xoá ô vật cản dày hơn
   (vật cản đặc như gầm bàn giữ nguyên) ⇒ không tạo lối đi giả.
5. Lấp túi "chưa biết" kín nằm trong vùng trống (≤ ``fill_unknown_m2``) → trống.
6. Xoá đốm trống lạc (không thuộc vùng trống lớn nhất, < ``free_speck_cm2``) → chưa biết.
"""
from __future__ import annotations

import hashlib
import math
from dataclasses import asdict, dataclass
from typing import Any

import cv2
import numpy as np

FREE, UNKNOWN, OCCUPIED = 0, 1, 2

# map_saver ghi ô chưa biết = 205 ⇒ p = (255-205)/255 = 0.19608. Với free_thresh 0.25 (mặc định Humble)
# map_server đọc 205 thành TRỐNG; 0.196 (giá trị ROS 1) giữ 205 là chưa biết, 254 vẫn là trống.
SLAM_FREE_THRESH = 0.196
SLAM_UNKNOWN_PIXEL = 205


def slam_unknown_misread(gray: np.ndarray, free_thresh: float, negate: bool = False) -> int:
    """Số ô 205 (chưa biết của map_saver) mà ngưỡng hiện tại sẽ đọc nhầm thành trống."""
    if negate or free_thresh <= SLAM_FREE_THRESH:
        return 0
    return int(np.count_nonzero(np.asarray(gray) == SLAM_UNKNOWN_PIXEL))


def classes_from_gray(gray: np.ndarray, free_thresh: float, occupied_thresh: float,
                      negate: bool = False) -> np.ndarray:
    """Ảnh PGM xám → lớp ô occupancy theo quy tắc dùng chung của dashboard."""
    g = np.asarray(gray, dtype=np.float32)
    probability = g / 255.0 if negate else (255.0 - g) / 255.0
    classes = np.full(g.shape, UNKNOWN, dtype=np.uint8)
    classes[probability <= free_thresh] = FREE
    classes[probability >= occupied_thresh] = OCCUPIED
    return classes


def canonical_pixels(free_thresh: float, occupied_thresh: float, negate: bool = False) -> tuple[int, int, int]:
    """Giá trị xám chuẩn (trống, chưa biết, vật cản) — cùng quy tắc ``_canonical_pixel``."""
    unknown = round(((free_thresh + occupied_thresh) * 0.5 if negate
                     else 1.0 - (free_thresh + occupied_thresh) * 0.5) * 255)
    return (0, unknown, 255) if negate else (255, unknown, 0)


def gray_from_classes(classes: np.ndarray, free_thresh: float, occupied_thresh: float,
                      negate: bool = False) -> np.ndarray:
    lut = np.array(canonical_pixels(free_thresh, occupied_thresh, negate), dtype=np.uint8)
    return lut[np.asarray(classes, dtype=np.uint8)]


def remove_single_cell_noise(classes: np.ndarray) -> tuple[np.ndarray, int]:
    """Bản numpy của "Lọc nhiễu 1 ô": ô vật cản lẻ giữa 8 ô trống → trống; ô trống giữa 8 ô vật cản → vật cản."""
    out = classes.copy()
    kernel = np.ones((3, 3), np.float32)
    kernel[1, 1] = 0
    free_n = cv2.filter2D((classes == FREE).astype(np.float32), -1, kernel, borderType=cv2.BORDER_CONSTANT)
    occ_n = cv2.filter2D((classes == OCCUPIED).astype(np.float32), -1, kernel, borderType=cv2.BORDER_CONSTANT)
    interior = np.zeros(classes.shape, bool)
    interior[1:-1, 1:-1] = True
    lone_occ = interior & (classes == OCCUPIED) & (free_n == 8)
    lone_free = interior & (classes == FREE) & (occ_n == 8)
    out[lone_occ] = FREE
    out[lone_free] = OCCUPIED
    return out, int(lone_occ.sum() + lone_free.sum())


@dataclass
class CleanupParams:
    min_speck_cm2: float = 100.0      # đốm vật cản nhỏ hơn ⇒ xoá (100 cm² = 4 ô ở 5 cm)
    gap_close_cm: float = 15.0        # khe tường hở ≤ ⇒ nối
    straighten: bool = True
    angle_tol_deg: float = 5.0        # chỉ nắn đoạn lệch hướng chính ≤ góc này
    min_wall_len_cm: float = 40.0     # đoạn ngắn hơn không coi là tường
    wall_thickness_cm: float = 10.0   # độ dày tối thiểu đều của tường; 0 = bỏ bước này
    fill_unknown_m2: float = 0.5      # túi chưa biết kín bên trong ≤ ⇒ trống
    free_speck_cm2: float = 5000.0    # vùng trống tách khỏi phòng chính < 0.5 m² (vd. sau khi nắn tường) ⇒ chưa biết


def _cells(cm: float, resolution: float) -> int:
    return max(0, int(round(cm / (resolution * 100.0))))


def _neighbour_majority_free(mask: np.ndarray, classes: np.ndarray) -> bool:
    ring = cv2.dilate(mask.astype(np.uint8), np.ones((3, 3), np.uint8)).astype(bool) & ~mask
    values = classes[ring]
    return bool(values.size) and np.count_nonzero(values == FREE) >= np.count_nonzero(values == UNKNOWN)


def wall_segments(occupied: np.ndarray, min_len_cells: int) -> np.ndarray:
    """Đoạn tường (x1, y1, x2, y2, góc_độ) trên khung xương lớp vật cản.

    HoughLinesP trên ảnh raster bắt nhầm các "bậc thang" của đường xiên nhẹ (một tường 3° thành các
    đoạn ngang dài ~19 ô), nên góc mỗi đoạn được KHỚP LẠI bằng ``cv2.fitLine`` trên chính các điểm khung
    xương quanh đoạn; đầu mút chiếu lên đường đã khớp.
    """
    skeleton = _thin(occupied)
    lines = cv2.HoughLinesP(skeleton, 1, np.pi / 360, threshold=max(4, min_len_cells // 2),
                            minLineLength=max(3, min_len_cells), maxLineGap=3)
    if lines is None:
        return np.zeros((0, 5), np.float64)
    pts_y, pts_x = np.nonzero(skeleton)
    pts = np.column_stack([pts_x, pts_y]).astype(np.float64)
    out = []
    for x1, y1, x2, y2 in lines.reshape(-1, 4).astype(np.float64):
        d = np.array([x2 - x1, y2 - y1])
        length = float(np.hypot(*d))
        if length < 1:
            continue
        u = d / length
        rel = pts - (x1, y1)
        along = rel @ u
        across = np.abs(rel[:, 0] * u[1] - rel[:, 1] * u[0])
        # Mở rộng 50 % mỗi đầu: một "bậc thang" ngắn được khớp cùng các bậc kề ⇒ ra đúng độ nghiêng thật.
        sel = (across <= 2.5) & (along >= -0.5 * length - 2) & (along <= 1.5 * length + 2)
        if np.count_nonzero(sel) < 3:
            continue
        vx, vy, x0, y0 = cv2.fitLine(pts[sel].astype(np.float32), cv2.DIST_HUBER, 0, 0.01, 0.01).ravel()
        t = (pts[sel] - (x0, y0)) @ np.array([vx, vy])
        a, b = (x0 + t.min() * vx, y0 + t.min() * vy), (x0 + t.max() * vx, y0 + t.max() * vy)
        out.append((a[0], a[1], b[0], b[1], math.degrees(math.atan2(vy, vx))))
    return np.array(out, np.float64).reshape(-1, 5)


def _thin(mask: np.ndarray) -> np.ndarray:
    img = (np.asarray(mask) > 0).astype(np.uint8) * 255
    if hasattr(cv2, "ximgproc"):
        return cv2.ximgproc.thinning(img)
    # Dự phòng: khung xương hình thái học (Lantuéjoul).
    skeleton = np.zeros_like(img)
    element = cv2.getStructuringElement(cv2.MORPH_CROSS, (3, 3))
    while cv2.countNonZero(img):
        eroded = cv2.erode(img, element)
        skeleton |= cv2.subtract(img, cv2.dilate(eroded, element))
        img = eroded
    return skeleton


def _geodesic_layers(skeleton: np.ndarray, start: tuple[int, int], depth: int) -> list[list[tuple[int, int]]]:
    """Các lớp BFS (8-láng giềng) trên khung xương tính từ ``start``, tối đa ``depth`` bước."""
    h, w = skeleton.shape
    seen = {start}
    layers = [[start]]
    for _ in range(depth):
        nxt = []
        for y, x in layers[-1]:
            for dy in (-1, 0, 1):
                for dx in (-1, 0, 1):
                    yy, xx = y + dy, x + dx
                    if 0 <= yy < h and 0 <= xx < w and skeleton[yy, xx] and (yy, xx) not in seen:
                        seen.add((yy, xx))
                        nxt.append((yy, xx))
        if not nxt:
            break
        layers.append(nxt)
    return layers


def bridge_wall_gaps(occupied: np.ndarray, gap_cells: int, width: int,
                     max_turn_deg: float = 40.0) -> tuple[np.ndarray, int]:
    """Nối đầu mút khung xương tới điểm khung xương gần nhất trong ≤ ``gap_cells`` khi điểm đó:

    * XA theo đường đi (geodesic > 3·gap) — tường bao phòng là vòng kín, khe chỉ biến nó thành chuỗi hở, hai
      bên khe cùng thành phần nhưng cách nhau cả vòng phòng;
    * nằm THEO HƯỚNG KÉO DÀI của đầu tường (lệch ≤ ``max_turn_deg``) — tránh nối lung tung ở vùng lộn xộn.
    """
    skeleton = _thin(occupied) > 0
    if not skeleton.any():
        return occupied.copy(), 0
    neighbours = cv2.filter2D(skeleton.astype(np.uint8), -1, np.ones((3, 3), np.float32),
                              borderType=cv2.BORDER_CONSTANT) - skeleton.astype(np.uint8)
    end_y, end_x = np.nonzero(skeleton & (neighbours == 1))
    sk_y, sk_x = np.nonzero(skeleton)
    out = occupied.astype(np.uint8).copy()
    added = 0
    depth = 3 * gap_cells + 2
    cos_limit = math.cos(math.radians(max_turn_deg))
    for y, x in zip(end_y, end_x):
        d2 = (sk_x - x) ** 2 + (sk_y - y) ** 2
        near = np.nonzero(d2 <= gap_cells ** 2)[0]
        if near.size == 0:
            continue
        layers = _geodesic_layers(skeleton, (int(y), int(x)), depth)
        back = [p for layer in layers[3:7] for p in layer]
        if len(layers) < 4 or not back:
            continue  # mẩu quá ngắn: không xác định được hướng
        by, bx = np.mean(back, axis=0)
        heading = np.array([x - bx, y - by], np.float64)
        heading /= max(1e-9, float(np.hypot(*heading)))
        local = {p for layer in layers for p in layer}
        best = None
        for k in near:
            target = (int(sk_y[k]), int(sk_x[k]))
            if target in local:
                continue
            v = np.array([sk_x[k] - x, sk_y[k] - y], np.float64)
            dist = float(np.hypot(*v))
            if dist == 0 or float(v @ heading) / dist < cos_limit:
                continue
            if best is None or d2[k] < d2[best]:
                best = k
        if best is None:
            continue
        before = int(out.sum())
        cv2.line(out, (int(x), int(y)), (int(sk_x[best]), int(sk_y[best])), 1, width)
        added += int(out.sum()) - before
    return out.astype(bool), added


def dominant_wall_angle(segments: np.ndarray) -> float | None:
    """Hướng tường chủ đạo theo modulo 90° (độ, trong [0, 90)), trọng số = chiều dài đoạn đã khớp."""
    if len(segments) == 0:
        return None
    # Trọng số = bình phương chiều dài: tường dài quyết định hướng, bậc thang ngắn gần như không.
    lengths = np.hypot(segments[:, 2] - segments[:, 0], segments[:, 3] - segments[:, 1]) ** 2
    angles = segments[:, 4] % 90.0
    hist = np.zeros(90)
    np.add.at(hist, np.floor(angles).astype(int) % 90, lengths)
    smooth = hist + 0.5 * (np.roll(hist, 1) + np.roll(hist, -1))  # vòng tròn modulo 90
    peak = int(np.argmax(smooth)) + 0.5
    delta = (angles - peak + 45.0) % 90.0 - 45.0
    near = np.abs(delta) <= 3.0
    if not near.any():
        return float(peak % 90.0)
    return float((peak + np.average(delta[near], weights=lengths[near])) % 90.0)


def snap_angle(dx: float, dy: float, base_deg: float = 0.0, step_deg: float = 45.0) -> tuple[float, float]:
    """Bắt vectơ (dx, dy) về góc gần nhất trong {base + k·step}, giữ nguyên chiều dài."""
    length = math.hypot(dx, dy)
    if length == 0:
        return 0.0, 0.0
    angle = math.degrees(math.atan2(dy, dx))
    snapped = base_deg + round((angle - base_deg) / step_deg) * step_deg
    return length * math.cos(math.radians(snapped)), length * math.sin(math.radians(snapped))


def straighten_walls(occupied: np.ndarray, resolution: float, params: CleanupParams,
                     thickness_cells: int, base: float | None = None) -> tuple[np.ndarray, float | None, int]:
    """Nắn tường: gom các mảnh thẳng hàng thành một bức tường, vẽ lại một đường thẳng đúng hướng chính.

    Mảnh (đoạn đã khớp) lệch hướng chính/vuông góc ≤ ``angle_tol_deg`` được gom khi cùng hướng, lệch vị trí
    pháp tuyến ≤ 2.5 ô và nối tiếp nhau (khe dọc ≤ max(khe nối, 3 ô) — cửa rộng hơn vẫn là hai bức tường).
    Vị trí pháp tuyến của mỗi bức tường = trung vị của các điểm khung xương thuộc nó. Trả
    (mask vật cản mới, góc chính, số bức tường đã nắn).
    """
    segments = wall_segments(occupied, _cells(params.min_wall_len_cm, resolution))
    if base is None:
        base = dominant_wall_angle(segments)
    if base is None:
        return occupied.copy(), None, 0
    width = max(1, thickness_cells)
    radius = max(3, width)
    merge_rho = 2.5  # ô; nấc tường thật (cột, hốc) > 12 cm không bị gộp phẳng
    merge_gap = max(3, _cells(params.gap_close_cm, resolution))
    skeleton = _thin(occupied) > 0
    sk_y, sk_x = np.nonzero(skeleton)
    sk = np.column_stack([sk_x, sk_y]).astype(np.float64)
    candidates = []  # (hướng 0/1, rho, t_min, t_max)
    for x1, y1, x2, y2, angle in segments:
        rel = (angle - base + 45.0) % 90.0 - 45.0
        if abs(rel) > params.angle_tol_deg:
            continue
        orient = int(round(((angle - base) % 180.0) / 90.0)) % 2
        theta = math.radians(base + 90.0 * orient)
        d = np.array([math.cos(theta), math.sin(theta)])
        nrm = np.array([-d[1], d[0]])
        ends = np.array([[x1, y1], [x2, y2]])
        t = ends @ d
        candidates.append((orient, float((ends @ nrm).mean()), float(t.min()), float(t.max())))
    walls = []  # gom tham lam theo (hướng, rho), rồi theo khoảng dọc
    for orient, rho, t0, t1 in sorted(candidates, key=lambda c: (c[0], c[1], c[2])):
        for wall in walls:
            if (wall["orient"] == orient and abs(wall["rho"] - rho) <= merge_rho
                    and t0 <= wall["t1"] + merge_gap and t1 >= wall["t0"] - merge_gap):
                n = wall["n"]
                wall["rho"] = (wall["rho"] * n + rho) / (n + 1)
                wall["t0"], wall["t1"], wall["n"] = min(wall["t0"], t0), max(wall["t1"], t1), n + 1
                break
        else:
            walls.append({"orient": orient, "rho": rho, "t0": t0, "t1": t1, "n": 1})
    straight = np.zeros(occupied.shape, np.uint8)
    explained = np.zeros(occupied.shape, bool)
    band = np.zeros(occupied.shape, np.uint8)
    for wall in walls:
        theta = math.radians(base + 90.0 * wall["orient"])
        d = np.array([math.cos(theta), math.sin(theta)])
        nrm = np.array([-d[1], d[0]])
        if len(sk):
            t_all, r_all = sk @ d, sk @ nrm
            # Kéo dài dọc khung xương cùng đường (mảnh lệch góc > tol nhưng nằm trên cùng bức tường).
            # Dải hẹp = merge_rho: mảnh song song lệch nấc (cột, hốc tường) KHÔNG bị kéo vào.
            on_line = np.abs(r_all - wall["rho"]) <= merge_rho
            ts = np.sort(t_all[on_line])
            t0, t1 = wall["t0"], wall["t1"]
            for t in ts[ts > t1]:
                if t - t1 > merge_gap:
                    break
                t1 = t
            for t in ts[ts < t0][::-1]:
                if t0 - t > merge_gap:
                    break
                t0 = t
            wall["t0"], wall["t1"] = t0, t1
            mine = on_line & (t_all >= t0 - 1) & (t_all <= t1 + 1)
            if np.count_nonzero(mine) >= 3:
                wall["rho"] = float(np.median(r_all[mine]))
        a = wall["t0"] * d + wall["rho"] * nrm
        b = wall["t1"] * d + wall["rho"] * nrm
        pa, pb = tuple(int(round(v)) for v in a), tuple(int(round(v)) for v in b)
        band[:] = 0
        cv2.line(band, pa, pb, 1, 2 * radius + 1)
        explained |= occupied & band.astype(bool)
        cv2.line(straight, pa, pb, 1, width, lineType=cv2.LINE_8)
    residual = occupied & ~explained   # đồ đạc, tường cong, góc: giữ nguyên
    return straight.astype(bool) | residual, base, len(walls)


def auto_clean(classes: np.ndarray, resolution: float,
               params: CleanupParams | None = None) -> tuple[np.ndarray, dict]:
    """Trả (lớp ô đã làm sạch, báo cáo). Không sửa mảng đầu vào."""
    p = params or CleanupParams()
    src = np.asarray(classes, dtype=np.uint8)
    out = src.copy()
    cell_cm2 = (resolution * 100.0) ** 2
    report: dict = {"params": asdict(p), "resolution_m": resolution}

    # 1) đốm vật cản nhỏ
    occ = (out == OCCUPIED).astype(np.uint8)
    count, labels, stats, _ = cv2.connectedComponentsWithStats(occ, connectivity=8)
    removed = 0
    for label in range(1, count):
        if stats[label, cv2.CC_STAT_AREA] * cell_cm2 < p.min_speck_cm2:
            mask = labels == label
            out[mask] = FREE if _neighbour_majority_free(mask, out) else UNKNOWN
            removed += 1
    report["specks_removed"] = removed

    # Hướng chính đo TRƯỚC khi nối khe (đóng hình thái học làm bậc thang mập ra, lệch góc).
    base_angle = None
    if p.straighten:
        base_angle = dominant_wall_angle(wall_segments(out == OCCUPIED, _cells(p.min_wall_len_cm, resolution)))

    # 2) nối khe tường: nối đầu mút khung xương với khung xương của bức tường KHÁC trong khoảng ≤ gap
    #    (không dùng đóng hình thái học — nó lấp cả khe giữa răng cưa và làm tường mập ra).
    gap = _cells(p.gap_close_cm, resolution)
    occupied = out == OCCUPIED
    bridged = 0
    if gap > 0:
        # Phép làm mảnh khung xương mài mỗi đầu tường ~nửa độ dày ⇒ bù (độ dày + 2) ô vào bán kính tìm.
        wall_w = max(1, _cells(p.wall_thickness_cm, resolution))
        occupied, bridged = bridge_wall_gaps(occupied, gap + wall_w + 2, wall_w)
    report["gap_cells_bridged"] = bridged

    # 3) nắn tường thẳng
    thickness = _cells(p.wall_thickness_cm, resolution)
    report["dominant_angle_deg"] = None
    report["segments_straightened"] = 0
    if p.straighten:
        occupied, base, snapped = straighten_walls(occupied, resolution, p, thickness, base_angle)
        report["dominant_angle_deg"] = None if base is None else round(base, 2)
        report["segments_straightened"] = snapped
        if gap > 0:  # hai nửa tường nắn ở vị trí hơi khác nhau có thể để hở đầu nối ⇒ nối lại lần nữa
            occupied, extra = bridge_wall_gaps(occupied, gap + max(1, thickness) + 2, max(1, thickness))
            bridged += extra
            report["gap_cells_bridged"] = bridged

    # 4) độ dày tối thiểu đều (chỉ THÊM, không xoá vật cản dày)
    if thickness > 1:
        skeleton = _thin(occupied) > 0
        disk = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (thickness, thickness))
        occupied = occupied | cv2.dilate(skeleton.astype(np.uint8), disk).astype(bool)

    # Ô tường cũ bị "giải phóng" bởi bước nắn: trống nếu xung quanh trống, ngược lại chưa biết.
    was_occ = out == OCCUPIED
    released = was_occ & ~occupied
    if released.any():
        free_near = cv2.dilate((out == FREE).astype(np.uint8), np.ones((3, 3), np.uint8)).astype(bool)
        out[released & free_near] = FREE
        out[released & ~free_near] = UNKNOWN
    out[occupied] = OCCUPIED

    # 5) túi chưa biết kín bên trong vùng trống
    unknown = (out == UNKNOWN).astype(np.uint8)
    count, labels, stats, _ = cv2.connectedComponentsWithStats(unknown, connectivity=4)
    filled_cells = 0
    max_cells = p.fill_unknown_m2 / (resolution ** 2)
    h, w = out.shape
    for label in range(1, count):
        x, y, bw, bh, area = stats[label]
        if area > max_cells or x == 0 or y == 0 or x + bw >= w or y + bh >= h:
            continue
        mask = labels == label
        ring = cv2.dilate(mask.astype(np.uint8), np.ones((3, 3), np.uint8)).astype(bool) & ~mask
        if np.count_nonzero(out[ring] == UNKNOWN) == 0 and np.count_nonzero(out[ring] == FREE) > 0:
            out[mask] = FREE
            filled_cells += int(area)
    report["unknown_filled_m2"] = round(filled_cells * resolution ** 2, 3)

    # 6) đốm trống lạc
    free = (out == FREE).astype(np.uint8)
    count, labels, stats, _ = cv2.connectedComponentsWithStats(free, connectivity=8)
    stray = 0
    if count > 2:
        main = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
        for label in range(1, count):
            if label != main and stats[label, cv2.CC_STAT_AREA] * cell_cm2 < p.free_speck_cm2:
                out[labels == label] = UNKNOWN
                stray += 1
    report["free_specks_removed"] = stray

    free_before = src == FREE
    report["free_cells_changed_pct"] = round(
        100.0 * np.count_nonzero(free_before & (out != FREE)) / max(1, np.count_nonzero(free_before)), 2)
    report["cells_changed"] = int(np.count_nonzero(out != src))
    return out, report


def describe_report(report: dict) -> str:
    """Một dòng tiếng Việt cho nhãn trạng thái của tool chỉnh bản đồ."""
    angle = report.get("dominant_angle_deg")
    return (
        f"Đốm xoá {report['specks_removed']} · ô nối khe {report['gap_cells_bridged']} · "
        f"bức tường nắn thẳng {report['segments_straightened']}"
        + (f" (hướng chính {angle:.1f}°)" if angle is not None else "")
        + f" · lấp {report['unknown_filled_m2']:.2f} m² chưa biết · đốm trống lạc {report['free_specks_removed']}"
        + f" · ô trống bị đổi {report['free_cells_changed_pct']:.1f}% · tổng ô đổi {report['cells_changed']:,}"
    )


def clear_outside_walls_preserve_regions(
    classes: np.ndarray,
    resolution: float,
    *,
    min_free_area_m2: float = 0.10,
    min_occupied_area_m2: float = 0.02,
    margin_cells: int = 2,
    return_mask: bool = False,
):
    """Conservative exterior cleanup that never deletes a substantial room.

    ``clear_outside_walls`` keeps only the largest free component.  That is
    useful for a single-room SLAM map, but it can erase a legitimate separate
    room, a closed closet or a second corridor.  The editor uses this safer
    variant instead:

    * keep every free component at least ``min_free_area_m2``;
    * keep every wall component touching a kept free component;
    * keep substantial occupied components even if they are not adjacent to
      free cells (outer walls / disconnected furniture);
    * turn only small free specks and small isolated occupied specks into
      UNKNOWN.

    It is deliberately conservative: exterior laser leakage is usually a
    small speck, while a real room is much larger than the default 0.10 m².
    """
    out = np.asarray(classes, dtype=np.uint8).copy()
    if out.ndim != 2 or out.size == 0:
        return (out, 0, np.zeros(out.shape, dtype=bool)) if return_mask else (out, 0)
    res = max(float(resolution), 1e-6)
    cell_m2 = res * res
    free = (out == FREE).astype(np.uint8)
    n, labels, stats, _ = cv2.connectedComponentsWithStats(free, connectivity=8)
    if n <= 1:
        return (out, 0, np.zeros(out.shape, dtype=bool)) if return_mask else (out, 0)

    keep_free = np.zeros(out.shape, dtype=bool)
    for label in range(1, n):
        area_m2 = int(stats[label, cv2.CC_STAT_AREA]) * cell_m2
        if area_m2 >= float(min_free_area_m2):
            keep_free |= labels == label
    if not keep_free.any():
        # Very small map or no free area: do not make destructive guesses.
        return (out, 0, np.zeros(out.shape, dtype=bool)) if return_mask else (out, 0)

    k = 2 * max(1, int(margin_cells)) + 1
    near = cv2.dilate(keep_free.astype(np.uint8), np.ones((k, k), np.uint8)).astype(bool)
    occ = (out == OCCUPIED).astype(np.uint8)
    m, occ_labels, occ_stats, _ = cv2.connectedComponentsWithStats(occ, connectivity=8)
    keep_occ = np.zeros(out.shape, dtype=bool)
    min_occ_px = max(1, int(round(float(min_occupied_area_m2) / cell_m2)))
    touching = np.unique(occ_labels[near & (occ == 1)])
    for label in range(1, m):
        area_px = int(occ_stats[label, cv2.CC_STAT_AREA])
        if label in touching or area_px >= min_occ_px:
            keep_occ |= occ_labels == label

    keep = keep_free | keep_occ
    changed = int(np.count_nonzero(~keep & (out != UNKNOWN)))
    out[~keep] = UNKNOWN
    if return_mask:
        return out, changed, keep
    return out, changed


def clear_outside_walls(classes: np.ndarray, margin_cells: int = 2) -> tuple[np.ndarray, int]:
    """Xoá mọi thứ NGOÀI tường bao (tia laser lọt qua khe, mảnh map lạc) ⇒ CHƯA BIẾT.

    Giữ vùng trống liền khối LỚN NHẤT (khu robot đã đi) và mọi khối tường chạm vào nó (giãn ``margin_cells``); các ô khác ⇒ UNKNOWN.
    Trả (classes mới, số ô đã đổi). Không có vùng trống ⇒ giữ nguyên.
    """
    out = classes.copy()
    free = (classes == FREE).astype(np.uint8)
    n, labels, stats, _ = cv2.connectedComponentsWithStats(free, connectivity=4)
    if n <= 1:
        return out, 0
    main = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    keep_free = labels == main
    k = 2 * max(1, int(margin_cells)) + 1
    near = cv2.dilate(keep_free.astype(np.uint8), np.ones((k, k), np.uint8)).astype(bool)
    occ = (classes == OCCUPIED).astype(np.uint8)
    m, occ_labels = cv2.connectedComponents(occ, connectivity=8)
    touching = np.unique(occ_labels[near & (occ == 1)])
    keep_occ = np.isin(occ_labels, touching[touching > 0])
    keep = keep_free | keep_occ
    changed = int(np.count_nonzero(~keep & (classes != UNKNOWN)))
    out[~keep] = UNKNOWN
    return out, changed


def uniform_walls(classes: np.ndarray, resolution: float, thickness_cm: float = 5.0, merge_cm: float = 10.0,
                  solid_cm: float = 25.0) -> tuple[np.ndarray, dict]:
    """ADR-050: tường MẢNH và ĐỀU cho Nav2 (như ảnh mẫu) — gộp tường đôi (dấu SLAM chồng/lag) rồi vẽ lại đúng một độ dày.

    1. Đóng hình thái học ``merge_cm`` ⇒ hai vệt tường song song cách nhau ≤ ``merge_cm`` thành một khối.
    2. Khối có lõi dày > ``solid_cm`` (đồ đạc đặc, cột) GIỮ NGUYÊN hình dạng — không tạo lối đi giả.
    3. Phần còn lại (tường) ⇒ khung xương ⇒ giãn đúng ``thickness_cm``.
    Ô vật cản bị bỏ ⇒ TRỐNG nếu kề vùng trống, ngược lại CHƯA BIẾT. Trả (lớp mới, báo cáo).
    """
    src = np.asarray(classes, dtype=np.uint8)
    out = src.copy()
    occ = (src == OCCUPIED).astype(np.uint8)
    if not occ.any():
        return out, {"merged_cells": 0, "thinned_cells": 0}
    gap = max(1, int(round(merge_cm / 100.0 / resolution)))          # số ô khe tối đa giữa hai vệt tường
    closed = occ.copy()
    for k in (np.ones((1, gap + 2), np.uint8), np.ones((gap + 2, 1), np.uint8)):   # đóng theo hàng / cột riêng ⇒ không lấp góc
        closed |= cv2.morphologyEx(occ, cv2.MORPH_CLOSE, k)
    closed = closed.astype(np.uint8)
    # chỉ lấp khe GIỮA tường (ô trống/chưa biết nằm kẹp), không phình khối ra ngoài
    dist = cv2.distanceTransform(closed, cv2.DIST_L2, 3) * resolution * 100.0
    core = (dist > solid_cm / 2.0).astype(np.uint8)
    solid = np.zeros_like(closed)
    if core.any():
        r = max(1, int(round(solid_cm / 2.0 / 100.0 / resolution)))
        solid = cv2.dilate(core, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * r + 1, 2 * r + 1))) & closed
    walls = closed & (1 - solid)
    skeleton = (_thin(walls) > 0).astype(np.uint8)
    t = max(1, int(round(thickness_cm / 100.0 / resolution)))
    thick = cv2.dilate(skeleton, np.ones((t, t), np.uint8)) if t > 1 else skeleton
    new_occ = ((thick & closed) | solid | (skeleton)).astype(bool)
    # không xoá vật cản lẻ không thuộc tường (đã xử lý ở bước đốm) — giữ ô gốc nằm ngoài vùng closed (không có)
    removed = (src == OCCUPIED) & ~new_occ
    added = new_occ & (src != OCCUPIED)
    free_near = cv2.dilate((src == FREE).astype(np.uint8), np.ones((3, 3), np.uint8)).astype(bool)
    out[new_occ] = OCCUPIED
    out[removed & free_near] = FREE
    out[removed & ~free_near] = UNKNOWN
    # Bịt: tường mỏng không được để vùng TRỐNG chạm thẳng CHƯA BIẾT (lối giả ra ngoài) — ô tường gốc nằm giữa hai bên ⇒ giữ.
    k3 = np.ones((3, 3), np.uint8)
    for _ in range(3):
        leak = (src == OCCUPIED) & (out != OCCUPIED) & cv2.dilate((out == FREE).astype(np.uint8), k3).astype(bool) \
            & cv2.dilate((out == UNKNOWN).astype(np.uint8), k3).astype(bool)
        if not leak.any():
            break
        out[leak] = OCCUPIED
    removed = (src == OCCUPIED) & (out != OCCUPIED)
    return out, {"merged_cells": int(added.sum()), "thinned_cells": int(removed.sum()),
                 "thickness_cm": thickness_cm, "merge_cm": merge_cm}


def nav2_ready_clean(classes: np.ndarray, resolution: float) -> tuple[np.ndarray, dict]:
    """ADR-050: "⚡ Làm sạch cho Nav2" một lần bấm: ngoài tường ⇒ chưa biết, đốm nhiễu, nối khe, gộp tường đôi, tường đều 5 cm."""
    step1, outside = clear_outside_walls(classes)
    params = CleanupParams(min_speck_cm2=max(75.0, 3.5 * (resolution * 100.0) ** 2), gap_close_cm=10.0, straighten=False,
                           wall_thickness_cm=0.0, fill_unknown_m2=0.5, free_speck_cm2=5000.0)
    step2, report = auto_clean(step1, resolution, params)
    step3, walls = uniform_walls(step2, resolution)
    report["outside_cells"] = outside
    report["uniform_walls"] = walls
    return step3, report


@dataclass(frozen=True)
class WorkingCleanParams:
    """Làm sạch working map — ngưỡng suy từ resolution, không hard-code pixel."""

    robot_radius_m: float = 0.14
    outer_margin_m: float = 0.08
    min_noise_area_cm2: float = 60.0
    max_speck_thickness_m: float = 0.06
    speck_isolation_m: float = 0.10
    max_gap_m: float = 0.12
    solid_thickness_m: float = 0.25
    smooth_contours: bool = True
    max_free_change_pct: float = 15.0
    max_occupied_increase_pct: float = 8.0
    max_bottleneck_loss_m: float = 0.04
    min_bottleneck_m: float = 0.25


@dataclass
class WorkingCleanResult:
    classes: np.ndarray
    before: np.ndarray
    changed_cells: int
    report: dict[str, Any]
    accepted: bool = True
    reasons: list[str] | None = None


def working_clean_signature(classes: np.ndarray, params: WorkingCleanParams,
                            protected_mask: np.ndarray | None = None) -> str:
    mask = (np.zeros(classes.shape, dtype=np.uint8) if protected_mask is None
            else np.ascontiguousarray(protected_mask, dtype=np.uint8))
    data = np.ascontiguousarray(classes, dtype=np.uint8).tobytes() + mask.tobytes()
    return hashlib.md5(data + repr(params).encode("utf-8")).hexdigest()[:16]


def clean_working_map(classes: np.ndarray, resolution: float,
                      params: WorkingCleanParams | None = None,
                      protected_mask: np.ndarray | None = None) -> WorkingCleanResult:
    """Sạch working map mà KHÔNG xoá vật cản hợp lệ bên trong.

    Vùng hợp lệ được suy từ ``FREE ∪ OCCUPIED`` (đã quan sát), không phải từ component
    FREE lớn nhất như ``clear_outside_walls``. Chỉ nhánh quét dư nằm xa lõi quan sát
    chính mới chuyển sang UNKNOWN; không tạo FREE giả.
    """
    from .map_quality import guardrail, wall_thickness_stats

    p = params or WorkingCleanParams()
    before = np.asarray(classes, dtype=np.uint8).copy()
    if before.ndim != 2:
        raise ValueError("classes phải là ảnh 2 chiều")
    res = max(float(resolution), 1e-6)
    protected = (np.zeros(before.shape, dtype=bool) if protected_mask is None
                 else np.asarray(protected_mask, dtype=bool))
    out = before.copy()
    report: dict[str, Any] = {"params": asdict(p), "resolution_m": res}

    # 1) Vùng ngoài map: observed nằm xa lõi đã quan sát lớn nhất ⇒ UNKNOWN.
    observed = before != UNKNOWN
    outside_changed = 0
    if observed.any():
        margin = max(1, int(math.ceil(p.outer_margin_m / res)))
        kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * margin + 1, 2 * margin + 1))
        core = cv2.erode(observed.astype(np.uint8), kernel).astype(bool)
        if core.any():
            count, labels, stats, _ = cv2.connectedComponentsWithStats(core.astype(np.uint8), connectivity=8)
            main = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
            inv = np.where(labels == main, 0, 255).astype(np.uint8)
            dist = cv2.distanceTransform(inv, cv2.DIST_L2, 5)
            outside = observed & (dist > margin + 1) & ~protected
            outside_changed = int(np.count_nonzero(outside & (out != UNKNOWN)))
            out[outside] = UNKNOWN
    report["outside_cells"] = outside_changed

    # 2) Nhiễu: chỉ component nhỏ, mỏng, cô lập. Vật cản tách rời bên trong được giữ.
    occ = (out == OCCUPIED).astype(np.uint8)
    count, labels, stats, _ = cv2.connectedComponentsWithStats(occ, connectivity=8)
    min_area = max(1, int(math.ceil((p.min_noise_area_cm2 / 10000.0) / (res * res))))
    max_thick = max(1.0, p.max_speck_thickness_m / res)
    iso = max(1, int(math.ceil(p.speck_isolation_m / res)))
    specks = 0
    for label in range(1, count):
        if int(stats[label, cv2.CC_STAT_AREA]) > min_area:
            continue
        mask = labels == label
        if (mask & protected).any():
            continue
        thick = 2.0 * float(cv2.distanceTransform(mask.astype(np.uint8), cv2.DIST_L2, 5).max())
        if thick > max_thick + 1.0:
            continue
        ring = cv2.dilate(mask.astype(np.uint8),
                          np.ones((2 * iso + 1, 2 * iso + 1), np.uint8)).astype(bool) & ~mask
        if np.count_nonzero(occ & ring):
            continue
        free_ring = int(np.count_nonzero(out[ring] == FREE))
        unknown_ring = int(np.count_nonzero(out[ring] == UNKNOWN))
        out[mask] = FREE if free_ring >= unknown_ring else UNKNOWN
        specks += 1
    report["specks_removed"] = specks

    # 3) Nối khe ngắn theo hướng/geodesic — không đóng hình thái học toàn cục.
    gap = max(0, int(round(p.max_gap_m / res)))
    thickness = max(1, int(round(0.03 / res)))
    bridged = 0
    if gap > 0:
        occ_bool = out == OCCUPIED
        bridged_mask, bridged = bridge_wall_gaps(occ_bool, gap + thickness + 2, thickness)
        out[bridged_mask & ~occ_bool & ~protected] = OCCUPIED
    report["gap_cells_bridged"] = int(bridged)

    # 4) Làm mượt biên tường mảnh; bỏ qua vật đặc và vùng người dùng vẽ.
    smoothed = 0
    if p.smooth_contours:
        occ = (out == OCCUPIED).astype(np.uint8)
        count, labels, stats, _ = cv2.connectedComponentsWithStats(occ, connectivity=8)
        solid_px = p.solid_thickness_m / res
        for label in range(1, count):
            mask = (labels == label).astype(np.uint8)
            if (mask.astype(bool) & protected).any():
                continue
            thick = 2.0 * float(cv2.distanceTransform(mask, cv2.DIST_L2, 5).max())
            if thick > solid_px:
                continue
            wall = cv2.medianBlur(mask * 255, 3) > 127
            wall |= mask.astype(bool)  # không bao giờ bỏ ô vật cản gốc — kể cả component nhỏ
            wall = cv2.morphologyEx(wall.astype(np.uint8), cv2.MORPH_CLOSE,
                                    np.ones((3, 3), np.uint8)).astype(bool)
            out[mask.astype(bool)] = FREE
            out[wall] = OCCUPIED
            smoothed += 1
    report["contours_smoothed"] = smoothed
    report["changed_cells"] = int(np.count_nonzero(out != before))
    report["components_before"] = int(max(0, count - 1))
    report["wall_thickness_before"] = wall_thickness_stats(before, res)
    report["wall_thickness_after"] = wall_thickness_stats(out, res)

    gate = guardrail(before, out, res,
                     max_free_change_pct=p.max_free_change_pct,
                     max_occupied_change_pct=p.max_occupied_increase_pct,
                     max_bottleneck_loss_m=p.max_bottleneck_loss_m,
                     min_bottleneck_m=p.min_bottleneck_m,
                     robot_radius_m=p.robot_radius_m)
    report["guardrail"] = gate
    report["accepted"] = bool(gate["ok"])
    if not gate["ok"]:
        return WorkingCleanResult(before.copy(), before, 0, report, False, list(gate["reasons"]))
    return WorkingCleanResult(out, before, int(report["changed_cells"]), report, True, [])


def costmap_levels_from_classes(classes: np.ndarray) -> np.ndarray:
    """Lớp ô (ảnh, hàng 0 = trên) ⇒ mức OccupancyGrid (hàng 0 = dưới) cho ``render_costmap_texture``."""
    c = np.asarray(classes)
    levels = np.where(c == OCCUPIED, 100, np.where(c == UNKNOWN, -1, 0)).astype(np.int16)
    return np.flipud(levels)
