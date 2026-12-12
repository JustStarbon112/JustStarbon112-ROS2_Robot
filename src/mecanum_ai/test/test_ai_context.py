"""ADR-031: AI hiểu bản đồ + costmap (tóm tắt thuần)."""
import math

import numpy as np
import pytest

from mecanum_ai.ai_context import free_space_8dirs, map_summary, path_length


def test_free_space_8dirs_on_local_costmap():
    g = np.zeros((120, 120), np.int16)          # 3 × 3 m, 0.025 m/ô, gốc (-1.5, -1.5), robot ở (0, 0)
    g[:, 100] = 100                             # tường x = +1.0 m
    g[20, :] = 99                               # dải inscribed y = -1.0 m
    free = free_space_8dirs(g, 0.025, (-1.5, -1.5), (0.0, 0.0, 0.0))
    assert free["trước"][1] and free["trước"][0] == pytest.approx(1.0, abs=0.03)
    assert free["phải"][1] and free["phải"][0] == pytest.approx(1.0, abs=0.03)
    assert not free["trái"][1] and free["trái"][0] == pytest.approx(1.5, abs=0.05)   # tới mép lưới
    rotated = free_space_8dirs(g, 0.025, (-1.5, -1.5), (0.0, 0.0, math.pi / 2))      # quay mặt sang +y
    assert rotated["phải"][1] and rotated["phải"][0] == pytest.approx(1.0, abs=0.03)


def test_map_summary_mentions_pose_destinations_nav_and_blocked():
    free = {"trước": (0.2, True), "trái": (1.4, False), "phải": (0.45, True)}
    txt = map_summary((1.0, 2.0, 0.0), [("Bàn làm việc", 3.0, 2.0), ("Cửa phòng", 1.0, 0.5)],
                      {"status": "ACTIVE", "goal_label": "Bàn làm việc"}, free, plan_len_m=2.1)
    assert "(1.00, 2.00)" in txt and "Bàn làm việc cách 2.0 m phía trước" in txt
    assert "Cửa phòng cách 1.5 m bên phải 90°" in txt
    assert "đang đi tới “Bàn làm việc”" in txt and "BỊ CHẮN: trước" in txt
    assert "trái: trống" in txt and "phải: hẹp" in txt and "HẸP (không nên đi xa): phải" in txt
    assert "chưa định vị" in map_summary(None, [], None, None)


def test_path_length():
    assert path_length([(0, 0), (3, 4), (3, 5)]) == pytest.approx(6.0)
