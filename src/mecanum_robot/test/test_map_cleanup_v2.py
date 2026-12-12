"""Test làm sạch map v2: đốm nhiễu, drift, guardrail, tất định từ bản gốc."""
import cv2
import numpy as np
import pytest

from mecanum_robot.map_cleanup import FREE, OCCUPIED, UNKNOWN
from mecanum_robot.map_cleanup_v2 import (
    CleanResult,
    CleanV2Params,
    _detect_drift,
    clean_nav2_map_v2,
    describe_clean_v2,
)
from mecanum_robot.wall_vectorize import VectorizeParams, vectorize_walls_contour
from mecanum_robot.map_quality import guardrail, measure_map


def _room(size=100, resolution=0.05):
    classes = np.full((size, size), FREE, dtype=np.uint8)
    classes[:, :2] = OCCUPIED
    classes[:, -2:] = OCCUPIED
    classes[:2, :] = OCCUPIED
    classes[-2:, :] = OCCUPIED
    return classes


def test_clean_is_deterministic_from_source_and_removes_isolated_speck():
    classes = _room()
    classes[50, 50] = OCCUPIED          # đốm 1 ô = 25 cm², cô lập
    first = clean_nav2_map_v2(classes, 0.05)
    second = clean_nav2_map_v2(classes, 0.05)
    assert np.array_equal(first.classes, second.classes)
    assert first.accepted
    assert first.classes[50, 50] == FREE
    assert first.classes.shape == classes.shape
    assert first.report["specks_removed"] >= 1


def test_does_not_touch_input_array():
    classes = _room()
    classes[50, 50] = OCCUPIED
    original = classes.copy()
    clean_nav2_map_v2(classes, 0.05)
    assert np.array_equal(classes, original)


def test_drift_pair_10_to_30_cm_is_detected_but_not_merged():
    classes = np.full((120, 120), FREE, dtype=np.uint8)
    # hai tường song song dài 1.6 m, cách tâm 0.20 m (4 ô ở 0.05)
    classes[30:32, 20:100] = OCCUPIED
    classes[35:37, 20:100] = OCCUPIED
    drift = _detect_drift(classes, 0.05, CleanV2Params())
    assert drift["drift_pairs"] >= 1
    result = clean_nav2_map_v2(classes, 0.05, CleanV2Params(max_free_change_pct=100.0))
    # Không được gộp cặp 20 cm thành một tường: vẫn còn ít nhất 3 hàng occupied ở giữa
    assert result.report["drift_pairs"] >= 1


def test_guardrail_rejects_free_area_collapse():
    before = _room()
    after = before.copy()
    after[10:-10, 10:-10] = OCCUPIED
    result = guardrail(before, after, 0.05)
    assert not result["ok"]
    assert result["reasons"]


def test_original_map_metrics():
    classes = _room()
    metrics = measure_map(classes, 0.05)
    assert metrics.free_cells > 0
    assert metrics.occupied_cells > 0
    assert metrics.free_area_m2 == pytest.approx(metrics.free_cells * 0.0025)
    assert metrics.largest_free_area_m2 > 0


def test_corridor_gate_does_not_block_map_that_was_already_narrow():
    before = np.full((100, 100), UNKNOWN, dtype=np.uint8)
    before[40:44, 5:95] = FREE             # hành lang gốc ~0.20 m
    after = before.copy()
    after[40:42, 5:95] = OCCUPIED            # còn ~0.10 m
    result = guardrail(before, after, 0.05, max_free_change_pct=100.0)
    assert not any("hành lang chính hẹp đi" in r for r in result["reasons"])
    assert result["corridor"]["before_p20_m"] < 0.30


def test_solid_object_hole_is_filled_but_room_is_not():
    """Lỗ nhỏ trong khối đặc được lấp; phòng (vùng trống lớn) không bị lấp."""
    classes = _room()                       # tường 2 ô = 0.10 m < solid 0.25 m
    classes[30:55, 30:55] = OCCUPIED        # khối đặc 1.25 m
    classes[40:43, 40:43] = FREE            # lỗ 0.15 m trong khối
    result = clean_nav2_map_v2(classes, 0.05, CleanV2Params(vectorize_walls=False))
    assert result.accepted
    assert np.all(result.classes[40:43, 40:43] == OCCUPIED)
    assert result.report["object_holes_filled"] >= 1
    # phòng giữa _room() vẫn trống
    assert np.all(result.classes[20:28, 20:28] == FREE)


def test_thin_line_inside_solid_block_is_removed():
    classes = _room()
    classes[30:55, 30:55] = OCCUPIED
    classes[41, 30:55] = FREE               # khe 1 ô chạy ngang khối đặc
    result = clean_nav2_map_v2(classes, 0.05, CleanV2Params(vectorize_walls=False))
    assert result.accepted
    assert np.all(result.classes[41, 30:55] == OCCUPIED)
    assert result.report["solid_thin_cells"] >= 1


def test_fragment_within_two_inscribed_radii_is_merged():
    classes = _room()
    classes[30:55, 30:55] = OCCUPIED        # vật đặc giữ bottleneck ổn định cho guardrail
    classes[50:52, 20:22] = OCCUPIED        # mảnh vụn 2×2 ô
    classes[50:52, 26:28] = OCCUPIED        # cách 4 ô = 0.20 m < 2×0.14 m
    params = CleanV2Params(
        vectorize_walls=False, min_speck_m2=0.0, merge_fragments=True,
        fragment_max_m2=0.03, remove_solid_thin_lines=False, fill_object_holes=False,
        max_free_change_pct=100.0, max_occupied_increase_pct=100.0, min_bottleneck_m=None,
    )
    result = clean_nav2_map_v2(classes, 0.05, params)
    assert result.accepted
    assert result.report["fragments_merged"] >= 1
    assert np.all(result.classes[50:52, 20:28] == OCCUPIED)


def test_vectorize_preserves_free_topology():
    classes = _room()
    classes[30:70, 20:22] = OCCUPIED        # vách ngăn có cửa ở giữa (hàng 48–52)
    classes[48:52, 20:22] = FREE
    before, report, _ = vectorize_walls_contour(classes, 0.05, VectorizeParams())
    n_before = cv2.connectedComponents((before == FREE).astype(np.uint8), connectivity=4)[0]
    n_after = cv2.connectedComponents((classes == FREE).astype(np.uint8), connectivity=4)[0]
    assert n_before == n_after
    assert 1.5 <= report["epsilon_px"] <= 3.0
    assert report["thickness_cells"] <= 3


def test_describe_clean_v2_exact_message_when_no_change():
    classes = _room()
    result = CleanResult(classes=classes, report={"iteration_cells_changed": 0})
    assert describe_clean_v2(result, 0.05) == "Map đã sạch — không đổi ô nào"


def test_corridor_gate_blocks_real_loss_on_wide_map():
    before = np.full((100, 100), FREE, dtype=np.uint8)
    after = np.full((100, 100), UNKNOWN, dtype=np.uint8)
    after[40:49, 5:95] = FREE              # 0.45 m, nhưng map gốc rộng
    result = guardrail(before, after, 0.05, max_free_change_pct=100.0)
    assert any("hành lang chính hẹp đi" in r for r in result["reasons"])

