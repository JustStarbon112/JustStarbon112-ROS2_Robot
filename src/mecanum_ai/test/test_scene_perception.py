"""ADR-027: YOLO11n + điểm 3D ⇒ /scene — kiểm phần thuần (giải mã, chiếu, định vị), không cần model/ROS."""
from pathlib import Path

import numpy as np
import pytest
import yaml

from mecanum_ai.geometry import frame_transforms
from mecanum_ai.scene_geometry import (COCO, Detection, decode_yolo, describe, letterbox, locate, person_near,
                                       project_base_points, summary_vi)

PKG = Path(__file__).resolve().parents[1]
W, H = 640, 480
K = np.array([[627.0, 0, 320], [0, 627.0, 240], [0, 0, 1]])
T_BASE_OPT, _ = frame_transforms((0.1766, 0.0, 0.140), (0.0, 0.0, 0.0))


def _fake_yolo(boxes_lb, nc=80, n=50):
    """Đầu ra (1, 4+nc, n): mỗi hộp letterbox (cx, cy, w, h, cls, score); còn lại điểm thấp."""
    out = np.zeros((1, 4 + nc, n), np.float32)
    out[0, 4:, :] = 0.01
    for i, (cx, cy, w, h, cls, s) in enumerate(boxes_lb):
        out[0, :4, i] = (cx, cy, w, h)
        out[0, 4 + cls, i] = s
    return out


def test_letterbox_and_decode_back_to_image_pixels():
    img = np.zeros((H, W, 3), np.uint8)
    lb, r, pad = letterbox(img, 640)
    assert lb.shape == (640, 640, 3) and r == pytest.approx(1.0) and pad == (0, 80)
    # hộp ảnh gốc (100, 50)–(300, 400) ⇒ letterbox tâm (200, 225+80)
    out = _fake_yolo([(200, 305, 200, 350, 0, 0.9), (202, 306, 198, 348, 0, 0.6), (500, 300, 80, 80, 56, 0.2)])
    dets = decode_yolo(out, r, pad, W, H, conf=0.35, iou=0.5)
    assert len(dets) == 1                                   # trùng bị NMS, ghế 0.2 dưới ngưỡng
    d = dets[0]
    assert d.label == "person" and (d.x1, d.y1, d.x2, d.y2) == pytest.approx((100, 50, 300, 400), abs=0.5)
    assert decode_yolo(out, r, pad, W, H, conf=0.1, classes=[56])[0].label == "chair"


def test_project_and_locate_box_at_known_distance():
    # "thùng" phẳng cách tâm base_link 1.0 m, lệch trái 0.2 m, rộng 0.30 m, cao 0.05–0.40 m + nền xa 2.5 m
    ys, zs = np.meshgrid(np.linspace(0.05, 0.35, 12), np.linspace(0.05, 0.40, 10))
    box = np.stack([np.full(ys.size, 1.0), ys.ravel(), zs.ravel()], 1)
    ys2, zs2 = np.meshgrid(np.linspace(-0.8, 0.8, 30), np.linspace(0.05, 0.55, 10))
    wall = np.stack([np.full(ys2.size, 2.5), ys2.ravel(), zs2.ravel()], 1)
    u, v, pts = project_base_points(np.vstack([box, wall]), T_BASE_OPT, K, W, H)
    ub, vb, _ = project_base_points(box, T_BASE_OPT, K, W, H)
    det = Detection(ub.min(), vb.min(), ub.max(), vb.max(), 0.8, COCO.index("suitcase"))
    loc = locate(det, u, v, pts)
    assert loc["distance_m"] == pytest.approx(np.hypot(1.0, 0.2), abs=0.06)
    assert loc["bearing_deg"] == pytest.approx(np.degrees(np.arctan2(0.2, 1.0)), abs=3)
    assert loc["width_m"] == pytest.approx(0.24, abs=0.06) and loc["height_m"] == pytest.approx(0.35, abs=0.06)
    obj = describe([det], [("cloud", u, v, pts)], K, T_BASE_OPT)[0]      # kích thước theo hộp ảnh: sát thật
    assert obj.width_m == pytest.approx(0.30, abs=0.03) and obj.height_m == pytest.approx(0.40, abs=0.03)


def test_describe_prefers_cloud_then_lidar_and_flags_person():
    person = np.array([[0.9, y, z] for y in np.linspace(-0.15, 0.15, 7) for z in np.linspace(0.05, 0.55, 8)])
    u, v, pts = project_base_points(person, T_BASE_OPT, K, W, H)
    det = Detection(u.min(), v.min(), u.max(), v.max(), 0.9, 0)
    lidar = np.array([[0.88, dy, 0.185] for dy in (-0.04, -0.02, 0.0, 0.02, 0.04)])
    lu, lv, lp = project_base_points(lidar, T_BASE_OPT, K, W, H)
    empty = (np.zeros(0), np.zeros(0), np.zeros((0, 3)))
    objs = describe([det], [("cloud", *empty), ("lidar", lu, lv, lp)])
    assert objs[0].source == "lidar" and objs[0].distance_m == pytest.approx(0.88, abs=0.03)
    objs = describe([det], [("cloud", u, v, pts), ("lidar", lu, lv, lp)])
    assert objs[0].source == "cloud" and objs[0].label_vi == "người"
    assert person_near(objs, 1.2) and not person_near(objs, 0.5)
    assert "người 0.90 m thẳng" in summary_vi(objs)
    d = objs[0].to_dict()
    assert set(d) >= {"label", "distance_m", "bearing_deg", "box_px", "source"} and isinstance(d["box_px"][0], int)


def test_unlocated_object_kept_without_distance():
    det = Detection(10, 10, 50, 50, 0.7, COCO.index("chair"))
    objs = describe([det], [])
    assert objs[0].distance_m is None and not person_near(objs) and "chưa rõ" in summary_vi(objs)


def test_person_chair_top2_is_ambiguous():
    """ADR-099: person 0.60 vs chair 0.55 cùng hộp ⇒ không được khẳng định chắc chắn 'người'."""
    out = np.zeros((1, 4 + 80, 20), np.float32)
    out[0, :4, 0] = (320, 320, 120, 260)
    out[0, 4 + COCO.index("person"), 0] = 0.60
    out[0, 4 + COCO.index("chair"), 0] = 0.55
    dets = decode_yolo(out, 1.0, (0, 80), W, H, conf=0.35)
    person = [d for d in dets if d.label == "person"][0]
    assert person.ambiguous and person.label2 == "chair"


def test_perception_off_by_default_and_observation_only():
    launch = (PKG / "launch" / "camera_3d.launch.py").read_text()
    assert 'DeclareLaunchArgument("perception", default_value="false"' in launch
    cfg = yaml.safe_load((PKG / "config" / "scene_perception.yaml").read_text())
    assert cfg["snapshot_url"].startswith("http://127.0.0.1")          # không thêm luồng tới Pi
    node = (PKG / "mecanum_ai" / "scene_perception_node.py").read_text()
    for forbidden in ("/robot/command", "cmd_vel", "speed_limit", "SpeedLimit"):
        assert forbidden not in node.split('"""', 2)[2], forbidden       # chỉ quan sát (luật 3, 5)


def test_custom_vocab_from_yoloe_seg_output():
    """ADR-034: YOLOE (seg) từ vựng tuỳ biến: đầu ra 4+nc+32 hàng, nhãn từ classes.json, không lọc 'lớp trong nhà'."""
    from mecanum_ai import scene_geometry as sg
    try:
        sg.set_class_names(["person", "cardboard box", "shoe"])
        out = np.zeros((1, 4 + 3 + 32, 60), np.float32)
        out[0, :4, 0] = (320, 320, 100, 80)
        out[0, 4 + 1, 0] = 0.8                                     # cardboard box
        out[0, 4 + 3:, 0] = 5.0                                    # hệ số mặt nạ không được coi là điểm lớp
        dets = sg.decode_yolo(out, 1.0, (0, 80), 640, 480, conf=0.35)
        assert [d.label for d in dets] == ["cardboard box"]
        assert sg.prefilter(dets, sg.FilterConfig())[0].label == "cardboard box"
        obj = sg.describe(dets, [])[0]
        assert obj.label_vi == "thùng carton"
    finally:
        sg.set_class_names([])
    assert sg.CLASS_NAMES == sg.COCO and not sg.CUSTOM_VOCAB


def test_yolo_objects_to_obstacle_points_adr041():
    """ADR-041: vật YOLO có vị trí 3D ⇒ lưới điểm cho VoxelLayer: đúng vị trí, ≥ 2 tầng voxel; bỏ vật không chắc/quá xa; người rộng ≥ 0.45 m."""
    import numpy as np
    from mecanum_ai.scene_geometry import objects_to_obstacle_points
    box = {"label": "suitcase", "x_m": 1.0, "y_m": 0.0, "width_m": 0.30, "height_m": 0.40, "certain": True}
    pts = objects_to_obstacle_points([box])
    assert pts.shape[1] == 3 and np.allclose(pts[:, 0], 1.0)
    assert pts[:, 1].min() == pytest.approx(-0.15, abs=0.03) and pts[:, 1].max() == pytest.approx(0.15, abs=0.03)
    assert len(np.unique(np.round(pts[:, 2], 2))) >= 2 and pts[:, 2].min() >= 0.10 - 1e-6 and pts[:, 2].max() <= 0.55 + 1e-6
    assert objects_to_obstacle_points([{**box, "certain": False}]).shape[0] == 0
    assert objects_to_obstacle_points([{**box, "x_m": 3.0}]).shape[0] == 0
    assert objects_to_obstacle_points([{"label": "chair", "x_m": None, "y_m": None}]).shape[0] == 0
    person = objects_to_obstacle_points([{"label": "person", "x_m": 0.0, "y_m": 1.0, "width_m": 0.2, "height_m": 1.7, "certain": True}])
    assert np.ptp(person[:, 0]) >= 0.44 and np.allclose(person[:, 1], 1.0)      # bề rộng vuông góc hướng nhìn (trục x)
    # ADR-111: ngưỡng an toàn Nav2 tách khỏi ngưỡng nhãn mềm AI.
    assert objects_to_obstacle_points([box], min_score=0.45).shape[0] == 0
    assert objects_to_obstacle_points([{**box, "score": 0.46}], min_score=0.45).shape[0] > 0


def test_scene_status_has_stage_counts_and_best_raw_contract():
    """ADR-111: status phải đủ để biết raw rơi ở prefilter hay confirm, kèm nhãn/score tốt nhất."""
    text = (PKG / "mecanum_ai" / "scene_perception_node.py").read_text(encoding="utf-8")
    for key in ("prefilter_detections", "confirmed_detections", "certain_objects", "best_raw", "filter_reasons"):
        assert key in text, key
