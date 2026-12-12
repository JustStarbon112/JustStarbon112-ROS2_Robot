"""ADR-107: tóm tắt chất lượng fusion camera + LiDAR cho AI."""
from mecanum_ai.fusion_quality import fusion_warnings, summary_vi


def test_fusion_quality_good_status():
    s = {"points": 1200, "anchors": 60, "inliers": 40, "rms_rel": 0.03,
         "pair_delta_s": 0.04, "frame_age_s": 0.1, "leveled": True}
    text = summary_vi(s)
    assert "1200 điểm" in text and "RMS 3.0%" in text and "Không thấy cảnh báo" in text
    assert fusion_warnings(s) == []


def test_fusion_quality_warns_on_bad_fit_and_stale():
    s = {"anchors": 5, "no_fit": 1, "pair_delta_s": 0.3, "rms_rel": 0.2,
         "level_reason": "imu_stale"}
    warn = fusion_warnings(s)
    assert any("fit" in w for w in warn)
    assert any("thời gian" in w for w in warn)
    assert any("anchor" in w for w in warn)
    assert "chưa có" in summary_vi(None)
