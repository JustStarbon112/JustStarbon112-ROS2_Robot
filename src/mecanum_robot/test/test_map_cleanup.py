"""ADR-024: tự động làm sạch map SLAM cho tool chỉnh bản đồ."""
import math

import cv2
import numpy as np
import pytest

from mecanum_robot.map_cleanup import (FREE, OCCUPIED, UNKNOWN, CleanupParams, auto_clean, canonical_pixels,
                                       classes_from_gray, dominant_wall_angle, gray_from_classes,
                                       remove_single_cell_noise, snap_angle, wall_segments)

RES = 0.05


def _room(angle_deg=3.0, seed=1):
    """Phòng 4.5×3.5 m xoay ``angle_deg``, tường 2 ô răng cưa, khe 2 ô, nhiễu, túi chưa biết, đồ đặc."""
    rng = np.random.default_rng(seed)
    h, w = 110, 130
    classes = np.full((h, w), UNKNOWN, np.uint8)
    box = cv2.boxPoints(((65.0, 55.0), (90.0, 70.0), angle_deg)).astype(np.int32)
    inside = np.zeros((h, w), np.uint8)
    cv2.fillPoly(inside, [box], 1)
    classes[inside.astype(bool)] = FREE
    walls = np.zeros((h, w), np.uint8)
    # Tường kiểu SLAM: đường tâm lắc ngẫu nhiên (σ 0.7 ô, tối đa 1.5) mỗi 10 ô một điểm, dày 2 ô.
    for i in range(4):
        a, b = box[i].astype(float), box[(i + 1) % 4].astype(float)
        n = max(2, int(np.linalg.norm(b - a) // 10))
        normal = np.array([-(b - a)[1], (b - a)[0]]) / np.linalg.norm(b - a)
        offsets = np.clip(rng.normal(0.0, 0.7, n + 1), -1.5, 1.5)
        offsets[0] = offsets[-1] = 0.0
        pts = [a + (b - a) * k / n + normal * offsets[k] for k in range(n + 1)]
        cv2.polylines(walls, [np.rint(pts).astype(np.int32)], False, 1, 2)
    classes[walls.astype(bool)] = OCCUPIED
    top_mid = ((box[1] + box[2]) / 2).astype(int)   # khe 2 ô giữa một cạnh
    gap = (slice(top_mid[1] - 3, top_mid[1] + 4), slice(top_mid[0], top_mid[0] + 2))
    classes[gap][classes[gap] == OCCUPIED] = FREE
    specks = [(40, 50), (70, 80), (55, 100)]
    for y, x in specks:
        classes[y, x] = OCCUPIED
    classes[30:34, 60:64] = UNKNOWN                  # túi chưa biết bên trong
    classes[3:6, 3:6] = FREE                         # đốm trống lạc ngoài phòng
    classes[60:66, 40:46] = OCCUPIED                 # đồ đạc đặc (không được khoét)
    return classes, specks, gap, angle_deg


def test_gray_roundtrip_and_canonical_values():
    classes = np.array([[FREE, UNKNOWN, OCCUPIED]], np.uint8)
    for negate in (False, True):
        gray = gray_from_classes(classes, 0.25, 0.65, negate)
        assert tuple(gray[0]) == canonical_pixels(0.25, 0.65, negate)
        assert np.array_equal(classes_from_gray(gray, 0.25, 0.65, negate), classes)
    assert canonical_pixels(0.25, 0.65) == (255, 140, 0)


def test_single_cell_noise_matches_old_rule():
    c = np.zeros((5, 5), np.uint8)
    c[2, 2] = OCCUPIED                    # vật cản lẻ giữa 8 ô trống
    out, n = remove_single_cell_noise(c)
    assert n == 1 and out[2, 2] == FREE
    c = np.full((5, 5), OCCUPIED, np.uint8)
    c[2, 2] = FREE                        # lỗ 1 ô giữa tường
    out, n = remove_single_cell_noise(c)
    assert n == 1 and out[2, 2] == OCCUPIED


def test_snap_angle_keeps_length():
    dx, dy = snap_angle(10.0, 1.0, 0.0, 45.0)
    assert dy == pytest.approx(0.0, abs=1e-9) and dx == pytest.approx(math.hypot(10, 1))
    dx, dy = snap_angle(5.0, 5.3, 0.0, 45.0)
    assert dx == pytest.approx(dy)
    dx, dy = snap_angle(10.0, 1.0, 3.0, 90.0)
    assert math.degrees(math.atan2(dy, dx)) == pytest.approx(3.0)


def test_dominant_angle_found_modulo_90():
    classes, *_ , angle = _room(3.0)
    segs = wall_segments(classes == OCCUPIED, 8)
    assert dominant_wall_angle(segs) == pytest.approx(angle, abs=1.0)


def _line_residual(mask, p1, p2, half_band=4):
    """Độ lệch chuẩn (ô) của KHUNG XƯƠNG tường quanh cạnh p1→p2 (bỏ 12 ô mỗi góc) so với đường khớp tốt nhất."""
    from mecanum_robot.map_cleanup import _thin
    p1, p2 = np.asarray(p1, float), np.asarray(p2, float)
    u = (p2 - p1) / np.linalg.norm(p2 - p1)
    a, b = p1 + 12 * u, p2 - 12 * u
    band = np.zeros(mask.shape, np.uint8)
    cv2.line(band, tuple(int(v) for v in a), tuple(int(v) for v in b), 1, 2 * half_band + 1)
    ys, xs = np.nonzero((_thin(mask) > 0) & band.astype(bool))
    pts = np.column_stack([xs, ys]).astype(np.float32)
    vx, vy, x0, y0 = cv2.fitLine(pts, cv2.DIST_L2, 0, 0.01, 0.01).ravel()
    dist = (pts[:, 0] - x0) * vy - (pts[:, 1] - y0) * vx
    return float(np.std(dist)), float(math.degrees(math.atan2(vy, vx)) % 90.0)


@pytest.mark.parametrize("seed", [1, 2, 3, 4, 5])
def test_auto_clean_full_pipeline(seed):
    classes, specks, gap, angle = _room(3.0, seed)
    out, report = auto_clean(classes, RES, CleanupParams(wall_thickness_cm=10.0))
    # 1) đốm bị xoá
    assert report["specks_removed"] >= len(specks)
    for y, x in specks:
        assert out[y, x] == FREE
    # 2) khe được nối: vùng trống trong phòng không còn thông ra ngoài
    rows, cols = gap
    around = out[max(0, rows.start - 3):rows.stop + 3, cols]   # tường có thể dời 1–2 hàng khi được nắn
    assert np.all(np.any(around == OCCUPIED, axis=0))         # mỗi cột của khe đều có tường
    free = (out == FREE).astype(np.uint8)
    _, labels = cv2.connectedComponents(free, connectivity=4)
    inner = labels[55, 65]
    assert inner != 0 and not np.any(labels[0, :] == inner) and not np.any(labels[:, 0] == inner)
    # 3) tường thẳng hơn và đúng góc chính
    base = report["dominant_angle_deg"]
    assert base == pytest.approx(angle, abs=1.5)        # nhiễu SLAM ⇒ ±1.5° (≤ 2.6 cm trên 1 m)
    assert report["segments_straightened"] >= 4
    box = cv2.boxPoints(((65.0, 55.0), (90.0, 70.0), angle))
    for i in range(4):                                    # 4 cạnh: thẳng tới giới hạn raster, song song góc chính
        a, b = box[i], box[(i + 1) % 4]
        before_std, _ = _line_residual(classes == OCCUPIED, a, b)
        after_std, after_angle = _line_residual(out == OCCUPIED, a, b)
        assert after_std < 0.4 and after_std <= before_std + 0.05
        assert after_angle == pytest.approx(base, abs=0.7)
    # 4) đồ đặc giữ nguyên (không bị khoét thành khung xương)
    assert np.all(out[60:66, 40:46] == OCCUPIED)
    # 5) túi chưa biết bên trong được lấp; 6) đốm trống lạc ngoài phòng → chưa biết
    assert np.all(out[30:34, 60:64] == FREE)
    assert np.all(out[3:6, 3:6] == UNKNOWN)
    # không ăn mất nhiều vùng trống
    assert report["free_cells_changed_pct"] < 6.0
    assert "Đốm xoá" in __import__("mecanum_robot.map_cleanup", fromlist=["describe_report"]).describe_report(report)


def test_auto_clean_respects_disabled_steps_and_input():
    classes, *_ = _room(0.0)
    original = classes.copy()
    params = CleanupParams(min_speck_cm2=0, gap_close_cm=0, straighten=False, wall_thickness_cm=0,
                           fill_unknown_m2=0, free_speck_cm2=0)
    out, report = auto_clean(classes, RES, params)
    assert np.array_equal(classes, original)          # không sửa mảng đầu vào
    assert np.array_equal(out, original) and report["cells_changed"] == 0
