"""One-button SAS cleaning pipeline: deterministic, physical, non-destructive."""

from __future__ import annotations

import base64

import numpy as np

from mecanum_robot import pre_nav_api
from mecanum_robot.map_clean_pipeline import run_clean_pipeline, run_outside_clean_pipeline
from mecanum_robot.map_cleanup import FREE, OCCUPIED, UNKNOWN, clear_outside_walls_preserve_regions


META = {
    "image": "map.pgm",
    "resolution": 0.05,
    "origin": [-1.0, 2.0, 0.0],
    "negate": 0,
    "occupied_thresh": 0.65,
    "free_thresh": 0.25,
    "width": 100,
    "height": 80,
}


def _payload(classes: np.ndarray) -> dict:
    gray = np.where(classes == FREE, 255, np.where(classes == OCCUPIED, 0, 205)).astype(np.uint8)
    return {
        "meta": dict(META, width=gray.shape[1], height=gray.shape[0]),
        "map_data_b64": base64.b64encode(gray.tobytes()).decode("ascii"),
        "virtual_shapes": [],
        "cost_profiles": {},
        "name": "pipeline_unit",
    }


def _two_room_map() -> np.ndarray:
    classes = np.full((80, 100), UNKNOWN, dtype=np.uint8)
    classes[10:30, 10:40] = FREE
    classes[8:32, 8:42] = OCCUPIED
    classes[10:30, 10:40] = FREE
    # A legitimate disconnected room must survive conservative exterior cleanup.
    classes[48:68, 60:92] = FREE
    classes[46:70, 58:94] = OCCUPIED
    classes[48:68, 60:92] = FREE
    classes[0, 0] = OCCUPIED  # tiny isolated laser speck
    return classes


def test_pipeline_preserves_shape_and_reports_stages():
    result = run_clean_pipeline(_two_room_map(), 0.05, {})
    assert result.classes.shape == (80, 100)
    assert result.report["pipeline"]["single_pass"] is True
    assert result.report["pipeline"]["source"] == "committed_map"
    labels = [row["stage"] for row in result.report["pipeline_stages"]]
    assert labels[:4] == ["noise", "unknown", "gaps", "duplicate"]
    assert "validation" in labels


def test_pipeline_is_deterministic_from_source():
    source = _two_room_map()
    first = run_clean_pipeline(source, 0.05, {})
    second = run_clean_pipeline(source, 0.05, {})
    assert np.array_equal(first.classes, second.classes)
    assert np.array_equal(source, _two_room_map())


def test_safe_exterior_keeps_disconnected_room_and_removes_only_speck():
    source = _two_room_map()
    out, changed = clear_outside_walls_preserve_regions(source, 0.05)
    assert changed >= 1
    assert out[20, 20] == FREE
    assert out[58, 75] == FREE
    assert out[0, 0] == UNKNOWN


def test_auto_pipeline_api_returns_candidate_and_statistics_without_file_io():
    result = pre_nav_api.apply_clean_operation({
        **_payload(_two_room_map()),
        "op": "auto_pipeline",
        "options": {"min_noise_area_cm2": 200, "max_gap_m": 0.15},
    })
    assert result["ok"] is True
    assert result["report"]["op"] == "auto_pipeline"
    assert result["report"]["pipeline_stages"]
    assert result["stats"]["before"]["free"] > 0
    out = np.frombuffer(base64.b64decode(result["map_data_b64"]), dtype=np.uint8).reshape(80, 100)
    assert out.shape == (80, 100)


def _bottle_map() -> np.ndarray:
    classes = np.full((80, 100), UNKNOWN, dtype=np.uint8)
    classes[8:32, 8:42] = OCCUPIED       # outer wall
    classes[10:30, 10:40] = FREE         # room
    classes[20:23, 20:23] = OCCUPIED     # static bottle inside the room
    classes[0, 0] = OCCUPIED             # laser speck outside the wall
    return classes


def test_outside_only_preserves_bottle_and_clears_external_speck():
    source = _bottle_map()
    result = run_outside_clean_pipeline(source, 0.05, {"tidy_walls": False})   # chế độ cũ: chỉ dọn ngoài
    assert result.accepted is True
    assert result.report["interior_preserved"] is True
    assert result.report["interior_changed_cells"] == 0
    # Bottle remains byte-identical, including all 3×3 cells.
    assert np.array_equal(result.classes[20:23, 20:23], source[20:23, 20:23])
    # Room free/wall interior remains unchanged.
    assert np.array_equal(result.classes[10:30, 10:40], source[10:30, 10:40])
    assert result.classes[8, 8] == source[8, 8]
    # Outside laser speck is removed to UNKNOWN.
    assert result.classes[0, 0] == UNKNOWN
    labels = [row["stage"] for row in result.report["pipeline_stages"]]
    assert labels == ["exterior", "validation"]


def test_outside_only_api_accepts_safe_exterior_result_without_guardrail():
    result = pre_nav_api.apply_clean_operation({
        **_payload(_bottle_map()),
        "op": "outside_only",
        "options": {},
    })
    assert result["ok"] is True
    assert result["accepted"] is True
    assert result["report"]["interior_changed_cells"] == 0
    out = np.frombuffer(base64.b64decode(result["map_data_b64"]), dtype=np.uint8).reshape(80, 100)
    assert out[21, 21] == 0  # bottle core remains occupied in PGM
    assert out[0, 0] == 205  # outside speck becomes unknown


def test_pipeline_keeps_physical_thresholds_at_another_resolution():
    # Same 2 m wide room at 0.025 and 0.05 m/px should remain two rooms; no
    # pixel-count constant is allowed to turn one room into noise.
    small = np.full((160, 200), UNKNOWN, dtype=np.uint8)
    small[20:60, 20:80] = FREE
    small[16:64, 16:84] = OCCUPIED
    small[20:60, 20:80] = FREE
    small[96:136, 120:184] = FREE
    small[92:140, 116:188] = OCCUPIED
    small[96:136, 120:184] = FREE
    out = run_clean_pipeline(small, 0.025, {})
    assert out.classes[40, 40] == FREE
    assert out.classes[116, 150] == FREE
    assert out.classes.shape == small.shape



def test_outside_clean_tidies_walls_but_keeps_interior_objects_exact():
    """2026-12-06: "Làm sạch ngoài map" gọn tường như làm sạch sâu nhưng mọi vật bên trong (kể cả lõi chưa biết) giữ nguyên từng ô."""
    from mecanum_robot.map_clean_pipeline import interior_obstacle_mask
    rng = np.random.default_rng(3)
    c = np.full((120, 140), UNKNOWN, dtype=np.uint8)
    c[20:100, 20:120] = 0
    for i in range(20, 100):                                   # tường trái răng cưa + tường đôi (dấu SLAM chồng)
        j = 20 + int(rng.integers(-1, 2))
        c[i, j - 2:j + 1] = OCCUPIED
        c[i, j + 2] = OCCUPIED
    c[19, 20:120] = c[100, 20:120] = OCCUPIED
    c[20:100, 119] = OCCUPIED
    c[50:53, 60:63] = OCCUPIED                                 # chai nước nhỏ
    c[70:76, 90:100] = OCCUPIED                                # bàn có lõi chưa biết
    c[72:74, 92:98] = UNKNOWN
    before, _ = interior_obstacle_mask(c, 0.05)
    result = run_outside_clean_pipeline(c, 0.05, {})
    assert result.accepted
    assert np.array_equal(result.classes[before], c[before])  # vật bên trong nguyên vẹn
    assert result.report["tidy_walls"]["interior_objects"] == 2
    walls = [row for row in result.report["pipeline_stages"] if row["stage"] == "walls"]
    assert walls and walls[0]["changed_cells"] > 0              # tường đã được làm gọn
