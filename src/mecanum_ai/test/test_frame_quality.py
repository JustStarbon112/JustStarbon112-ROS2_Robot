"""ADR-027 bổ sung: tiền xử lý trước YOLO + lọc sau YOLO (số mặc định theo đo thật 2026-11-17)."""
import numpy as np
import pytest

from mecanum_ai.frame_quality import PreprocessConfig, enhance_low_light, frame_stats, gamma_for, quality_gate
from mecanum_ai.scene_geometry import (COCO, Detection, FilterConfig, SceneObject, TemporalConfirm, prefilter,
                                       prefilter_with_reason, size_plausible)

RNG = np.random.default_rng(0)


def _scene(level, noise=4.0, blur=False):
    """Ảnh 480×640 có các ô vân (chi tiết) ở độ sáng ``level``."""
    import cv2
    img = np.full((480, 640, 3), level, np.float32)
    for y in range(0, 480, 40):
        for x in range(0, 640, 40):
            if (x // 40 + y // 40) % 2:
                img[y:y + 40, x:x + 40] *= 1.6
    img += RNG.normal(0, noise, img.shape)
    img = np.clip(img, 0, 255).astype(np.uint8)
    return cv2.GaussianBlur(img, (31, 31), 0) if blur else img


def test_bright_frame_is_passed_through_unchanged():
    img = _scene(140)
    st = frame_stats(img)
    out, done = enhance_low_light(img, st, PreprocessConfig())
    assert not done and out is img and quality_gate(st, PreprocessConfig()) is None


def test_dim_frame_gets_mild_gamma_only():
    img = _scene(35)
    st = frame_stats(img)
    out, done = enhance_low_light(img, st, PreprocessConfig())
    assert done
    after = frame_stats(out).luma
    assert 60 <= after <= 100                                    # về quanh target 80, không bị thổi lên 110+
    assert 1 / PreprocessConfig().max_gamma_boost <= gamma_for(st.luma, PreprocessConfig()) < 1


def test_gate_dark_and_blur_only_when_moving():
    cfg = PreprocessConfig()
    assert quality_gate(frame_stats(_scene(5, noise=1)), cfg) == "tối"
    blurry = frame_stats(_scene(120, noise=0.5, blur=True))
    assert quality_gate(blurry, cfg, moving=False) is None      # đứng yên: ảnh mềm vẫn dùng
    assert quality_gate(blurry, cfg, moving=True) == "nhoè"
    assert quality_gate(frame_stats(_scene(120)), cfg, moving=True) is None


def _det(label, score, x=100, y=100, w=80, h=120):
    return Detection(x, y, x + w, y + h, score, COCO.index(label))


def test_prefilter_drops_outdoor_low_score_and_tiny_boxes():
    cfg = FilterConfig()
    dets = [_det("person", 0.61), _det("bird", 0.26), _det("airplane", 0.9), _det("cup", 0.45),
            _det("cup", 0.55), _det("chair", 0.8, w=10, h=10)]
    kept = [(d.label, d.score) for d in prefilter(dets, cfg)]
    assert kept == [("person", 0.61), ("cup", 0.45), ("cup", 0.55)]
    reasons = [(d.label, reason) for d, reason in prefilter_with_reason(dets, cfg)]
    assert ("airplane", "outdoor_class") in reasons and ("bird", "low_score") in reasons
    assert ("chair", "tiny_box") in reasons and ("person", None) in reasons


def test_adr111_defaults_match_runtime_config_and_safety_threshold():
    """ADR-111: default dataclass, YAML runtime và ngưỡng obstacle phải khớp để test đại diện runtime."""
    from pathlib import Path

    import yaml
    cfg = yaml.safe_load((Path(__file__).resolve().parents[1] / "config" / "scene_perception.yaml").read_text())
    f = cfg["filter"]
    assert f["conf_person"] == pytest.approx(FilterConfig().conf_person)
    assert f["conf_small"] == pytest.approx(FilterConfig().conf_small)
    assert f["conf_default"] == pytest.approx(FilterConfig().conf_default)
    assert f["min_box_px"] == pytest.approx(FilterConfig().min_box_px)
    assert f["confirm_hits"] == FilterConfig().confirm_hits
    assert f["confirm_window"] == FilterConfig().confirm_window
    assert f["match_iou"] == pytest.approx(FilterConfig().match_iou)
    assert f["obstacle_min_score"] == pytest.approx(FilterConfig().obstacle_min_score)


def test_temporal_confirm_needs_two_of_three_frames():
    tc = TemporalConfirm(hits=2, window=3)
    p = _det("person", 0.7)
    assert tc.update([p]) == []                                 # lóe 1 khung: chưa báo
    assert [d.label for d in tc.update([_det("person", 0.7, x=105)])] == ["person"]
    assert tc.update([_det("chair", 0.9, x=400)]) == []          # lớp khác, chỗ khác
    tc.reset()
    assert tc.update([p]) == []


def test_temporal_confirm_debug_reports_seen_and_needed():
    tc = TemporalConfirm(hits=2, window=3)
    confirmed, debug = tc.update_with_debug([_det("person", 0.7)])
    assert confirmed == [] and debug[0]["seen"] == 1 and debug[0]["needed"] == 2
    confirmed, debug = tc.update_with_debug([_det("person", 0.7, x=105)])
    assert [d.label for d in confirmed] == ["person"] and debug[0]["seen"] == 2


def test_size_sanity_marks_impossible_objects_uncertain():
    cfg = FilterConfig()
    cup = SceneObject("cup", "cốc", 0.6, [0, 0, 1, 1], distance_m=1.0, width_m=0.8, height_m=0.3)
    person = SceneObject("person", "người", 0.6, [0, 0, 60, 120], distance_m=1.0,
                         width_m=0.45, height_m=1.70, source="cloud")
    # ADR-099: ghế thấp/bè hoặc box gần vuông không được coi là người chắc chắn.
    chair_like = SceneObject("person", "người", 0.6, [0, 0, 100, 80], distance_m=1.0,
                             width_m=0.55, height_m=0.80, source="cloud")
    unknown = SceneObject("cup", "cốc", 0.6, [0, 0, 1, 1])
    assert not size_plausible(cup, cfg) and size_plausible(person, cfg) and size_plausible(unknown, cfg)
    assert not size_plausible(chair_like, cfg)


@pytest.mark.parametrize("key", ["preprocess", "filter"])
def test_config_sections_match_dataclasses(key):
    from pathlib import Path

    import yaml
    cfg = yaml.safe_load((Path(__file__).resolve().parents[1] / "config" / "scene_perception.yaml").read_text())
    fields = (PreprocessConfig if key == "preprocess" else FilterConfig).__dataclass_fields__
    assert set(cfg[key]) <= set(fields)
    assert cfg["preprocess"]["clahe_clip"] == 0 and cfg["preprocess"]["denoise"] is False   # đo: hại YOLO
