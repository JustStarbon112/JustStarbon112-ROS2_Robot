"""AI xem & chuẩn hoá map trong tool chỉnh bản đồ (ADR-036): số liệu map, kẹp thông số AI, đọc câu trả lời."""
import numpy as np
import pytest

from mecanum_robot.map_ai import map_stats, params_from_ai, parse_ai_reply, stats_text
from mecanum_robot.map_cleanup import FREE, OCCUPIED, UNKNOWN, CleanupParams


def _room():
    """Phòng 4×3 m ô 5 cm: tường dày 2 ô, một khe 10 cm ở tường trên, 3 đốm nhiễu, một lỗ chưa biết bên trong."""
    c = np.full((70, 90), UNKNOWN, np.uint8)
    c[5:65, 5:85] = FREE
    c[5:7, 5:85] = OCCUPIED
    c[63:65, 5:85] = OCCUPIED
    c[5:65, 5:7] = OCCUPIED
    c[5:65, 83:85] = OCCUPIED
    c[5:7, 40:42] = FREE                                    # khe 10 cm ⇒ tường trên thành 2 khối
    for y, x in ((20, 20), (30, 50), (45, 70)):
        c[y, x] = OCCUPIED                                  # đốm 25 cm² < 100 cm²
    c[30:34, 30:34] = UNKNOWN                               # lỗ chưa biết 0.04 m²
    return c


def test_map_stats_counts_noise_gap_holes_and_axis():
    s = map_stats(_room(), 0.05)
    assert s["size_m"] == [4.5, 3.5]
    assert s["small_specks"] == 3
    assert s["wall_gaps_le_15cm"] == 1
    assert s["unknown_holes"] == 1 and s["unknown_holes_m2"] == pytest.approx(0.04)
    assert s["dominant_wall_angle_deg"] is not None
    assert min(abs(s["dominant_wall_angle_deg"] - a) for a in (0.0, 90.0)) < 2.0
    text = stats_text(s)
    assert "3 đốm nhiễu" in text and "1 chỗ hở hẹp" in text


def test_params_from_ai_clamps_and_keeps_unknown_keys_out():
    base = CleanupParams(min_speck_cm2=80.0)
    p, notes = params_from_ai({"gap_close_cm": 500, "angle_tol_deg": "x", "straighten": "có", "free_speck_m2": 1,
                               "hack": 1}, base)
    assert p.gap_close_cm == 100.0 and p.min_speck_cm2 == 80.0 and p.straighten is True
    assert p.free_speck_cm2 == 10000.0 and p.angle_tol_deg == base.angle_tol_deg
    assert any("kẹp" in n for n in notes) and any("angle_tol_deg" in n for n in notes)
    p2, _ = params_from_ai(None, base)
    assert p2 == base


def test_parse_ai_reply_variants():
    assert parse_ai_reply('{"comment": "Ổn", "params": {"min_speck_cm2": 200}}') == {
        "comment": "Ổn", "params": {"min_speck_cm2": 200}}
    flat = parse_ai_reply('Đây: {"say": "Nhiễu nhiều", "min_speck_cm2": 300, "x": 1}')
    assert flat == {"comment": "Nhiễu nhiều", "params": {"min_speck_cm2": 300}}
    assert parse_ai_reply("Map ổn, không cần sửa.") == {"comment": "Map ổn, không cần sửa.", "params": {}}
