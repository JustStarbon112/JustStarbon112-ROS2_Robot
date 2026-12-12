"""ADR-030: phần tất định của trợ lý AI — đơn vị, kẹp, 8 hướng, chặn lối đi (không cần LLM/ROS)."""
import math

import numpy as np
import pytest

from mecanum_ai.ai_intent import (DIRECTIONS, UNTIL_BLOCKED, Intent, camera_front_clearance, is_robot_related,
                                  motion_blocked, needs_action, needs_map_context, needs_obstacle_context,
                                  needs_vision, parse_llm_json, parse_search_command, parse_simple_command,
                                  path_clearance, scene_status_context, validate)

ST = ["Station A", "Station B", "Sạc"]


@pytest.mark.parametrize("raw,dist", [
    ({"intent": "move", "direction": "forward", "value": 50, "unit": "cm"}, 0.50),     # LLM từng biến thành 50 m
    ({"intent": "move", "direction": "left", "value": 20, "unit": "phân"}, 0.20),
    ({"intent": "move", "direction": "backward", "value": 1, "unit": "m"}, 1.00),
    ({"intent": "move", "direction": "forward_right", "value": "30 cm", "unit": "cm"}, 0.30),
    ({"intent": "move", "direction": "forward", "value": 25, "unit": "m"}, 25.0),         # ADR-037: không giới hạn
    ({"intent": "move", "direction": "forward", "value": 50, "unit": "none"}, 0.50),     # không đơn vị ⇒ hiểu là cm
    ({"intent": "move", "direction": "forward", "value": None, "unit": "none"}, UNTIL_BLOCKED),  # tới khi gặp vật cản
])
def test_move_units_and_clamp(raw, dist):
    it = validate(raw, ST)
    assert it.kind == "move" and it.distance_m == pytest.approx(dist)


def test_eight_mecanum_directions_are_unit_vectors_in_ros_frame():
    assert len(DIRECTIONS) == 8
    it = Intent("move", direction="left")
    assert it.unit_vector == (0.0, 1.0)                                  # ROS: +y = trái
    vx, vy = Intent("move", direction="forward_right").unit_vector
    assert vx == pytest.approx(math.sqrt(0.5)) and vy == pytest.approx(-math.sqrt(0.5))


def test_turn_goto_stop_and_invalid():
    t = validate({"intent": "turn", "direction": "right", "value": 90, "unit": "deg"}, ST)
    assert t.kind == "turn" and t.angle_deg == 90
    assert validate({"intent": "goto", "station": "trạm sạc"}, ST).station == "Sạc"
    assert validate({"intent": "goto", "station": "station a"}, ST).station == "Station A"
    assert validate({"intent": "goto", "station": "bếp"}, ST).kind == "invalid"
    assert validate({"intent": "stop"}, ST).kind == "stop"
    assert validate({"intent": "fly"}, ST).kind == "invalid"
    assert validate({"intent": "turn", "direction": "forward"}, ST).kind == "invalid"


def test_parse_llm_json_tolerates_wrapping():
    assert parse_llm_json('```json\n{"intent": "stop"}\n```') == {"intent": "stop"}
    assert parse_llm_json("không phải json") == {}


def _wall(x0, y0, x1, y1, n=40):
    return np.column_stack([np.linspace(x0, x1, n), np.linspace(y0, y1, n)])


def test_path_clearance_and_blocking():
    wall_ahead = _wall(0.60, -0.5, 0.60, 0.5)                          # tường ngang trước mặt cách tâm 0.60 m
    assert path_clearance(wall_ahead, (1, 0)) == pytest.approx(0.60 - 0.19, abs=0.01)
    assert path_clearance(wall_ahead, (0, 1)) == math.inf               # đi ngang trái: không chắn
    fwd = Intent("move", direction="forward", distance_m=0.5)
    assert motion_blocked(fwd, wall_ahead, person_near=False) == ""     # còn 41 cm ≥ 30 cm
    close = _wall(0.40, -0.5, 0.40, 0.5)
    assert "lối đi bị chắn" in motion_blocked(fwd, close, person_near=False)
    assert "người" in motion_blocked(fwd, np.zeros((0, 2)), person_near=True)
    back = Intent("move", direction="backward", distance_m=0.5)
    assert motion_blocked(back, close, person_near=True) == ""          # lùi khỏi người/vật phía trước: cho phép


def test_gap_between_two_obstacles_is_passable_only_if_wide_enough():
    """Khe giữa 2 vật phía trước: đủ rộng (thân 28 cm + lề 2×3 cm = 34 cm) thì không chặn, hẹp hơn thì chặn."""
    def two_posts(gap):
        half = gap / 2
        return np.vstack([_wall(0.45, half, 0.45, half + 0.3), _wall(0.45, -half, 0.45, -half - 0.3)])
    fwd = Intent("move", direction="forward", distance_m=0.8)
    assert motion_blocked(fwd, two_posts(0.40), person_near=False) == ""
    assert "lối đi bị chắn" in motion_blocked(fwd, two_posts(0.30), person_near=False)


def test_simple_voice_commands_use_transcript_units_not_llm_guess():
    it = parse_simple_command("tiến hai mươi cm")
    assert it is not None and it.kind == "move" and it.direction == "forward"
    assert it.distance_m == pytest.approx(0.20)          # không được thành 20 m
    assert parse_simple_command("tiến 20 cm").distance_m == pytest.approx(0.20)
    assert parse_simple_command("lùi 30 phân").distance_m == pytest.approx(0.30)
    assert parse_simple_command("sang trái 15 cm").direction == "left"
    assert parse_simple_command("quay trái 90 độ").angle_deg == pytest.approx(90)
    assert parse_simple_command("quay phải").angle_deg == pytest.approx(90)
    assert parse_simple_command("yêu robot") is None
    assert parse_simple_command("đi tới bếp") is None
    assert parse_simple_command("quay trái có gì") is None
    assert parse_simple_command("tiến 20 cm có vật cản không") is None


def test_generic_search_command_resolves_target_and_rejects_unknown():
    it = parse_search_command("robot tìm quả bóng trong phòng")
    assert it is not None and it.kind == "search"
    assert it.target_label == "sports_ball" and it.target == "quả bóng"
    assert parse_search_command("tìm chai nước").target_label == "bottle"
    bad = parse_search_command("tìm chìa khóa")
    assert bad is not None and bad.kind == "invalid"
    assert "chưa nhận diện" in bad.say
    assert parse_search_command("hôm nay trời đẹp") is None


def test_robot_domain_filter_ignores_offtopic_but_keeps_commands_and_sensors():
    assert is_robot_related("tiến 20 cm")
    assert is_robot_related("robot phía trước có gì")
    assert is_robot_related("robot tìm quả bóng")
    assert is_robot_related("yêu robot")
    assert not is_robot_related("robot thời tiết hôm nay thế nào")
    assert not is_robot_related("hôm nay trời đẹp")


def test_camera_depth_and_yolo_participate_in_motion_gate():
    fwd = Intent("move", direction="forward", distance_m=0.5)
    empty = np.zeros((0, 2))
    assert "camera depth" in motion_blocked(fwd, empty, False, 0.10, depth_front=0.12)
    obj = [{"label": "bottle", "certain": True, "distance_m": 0.20, "bearing_deg": 0.0}]
    assert "camera/YOLO 3D" in motion_blocked(fwd, empty, False, 0.10, camera_objects=obj)
    # Vật mục tiêu đang tìm không bị coi là vật cản.
    assert motion_blocked(fwd, empty, False, 0.10, camera_objects=obj, exclude_label="bottle") == ""
    assert camera_front_clearance(obj) == pytest.approx(0.01)


def test_stop_shortcut_is_biased_to_stopping():
    from mecanum_ai.ai_intent import is_stop_command
    for t in ("dừng", "Dừng lại!", "dung lai", "đứng lại", "STOP", "dừng lại ngay", "phanh", "dừng xe đi"):
        assert is_stop_command(t), t
    for t in ("sang trái hai mươi phân", "phía trước có gì", "tiến lên rồi dừng lại ở cửa phòng bếp nhé"):
        assert not is_stop_command(t), t


def test_adr037_unlimited_distance_and_unitless_metres():
    from mecanum_ai.ai_intent import MAX_RUN_S, validate
    assert validate({"intent": "move", "direction": "forward", "value": 2, "unit": "none"}, []).distance_m == pytest.approx(2.0)
    assert validate({"intent": "move", "direction": "forward", "value": 8, "unit": "none"}, []).distance_m == pytest.approx(8.0)
    assert validate({"intent": "move", "direction": "forward", "value": 50, "unit": "none"}, []).distance_m == pytest.approx(0.5)
    far = validate({"intent": "move", "direction": "left", "value": 40, "unit": "m"}, [])
    assert far.distance_m == pytest.approx(40.0) and not any("giới hạn" in n for n in far.notes)
    until = validate({"intent": "move", "direction": "forward", "value": 0, "unit": "none"}, [])
    assert until.distance_m == UNTIL_BLOCKED and any("vật cản" in n for n in until.notes)
    assert MAX_RUN_S == 600.0


def test_robot_mecanum_identity_and_self_reference_fix():
    from mecanum_ai.ai_intent import fix_self_reference, system_prompt, validate
    assert "Robot Mecanum" in system_prompt([]) and "KHÔNG giới hạn" in system_prompt([])
    assert fix_self_reference("Mình là Raspberry Pi 4, mình chỉ là cổng kết nối.") == "Raspberry Pi 4 của mình chỉ là cổng kết nối."
    assert fix_self_reference("Mình là ESP32, mình xử lý encoder.") == "ESP32 của mình xử lý encoder."
    assert fix_self_reference("Mình là Robot Mecanum.") == "Mình là Robot Mecanum."
    it = validate({"intent": "answer", "say": "Mình là STM32 và điều khiển motor."}, [])
    assert it.say.startswith("STM32 của mình")


def test_adr035_twist_follows_pwm_slider_like_gamepad():
    import math
    from mecanum_ai.ai_intent import slider_speed, stop_clearance_for, twist_for
    vmax = 60.0 * 2 * math.pi * 0.040 / 60.0
    # ADR-039: thang 100–200 — 100 ≈ 30 rpm (½ vmax), 200 ≈ 60 rpm (vmax)
    assert slider_speed(200, vmax) == pytest.approx(vmax)
    assert slider_speed(100, vmax) == pytest.approx(vmax / 2)
    assert slider_speed(50, vmax) == pytest.approx(vmax / 2)                     # dưới sàn ⇒ 100
    assert slider_speed(255, vmax) == pytest.approx(vmax)                        # trên trần ⇒ 200
    fwd = twist_for(Intent("move", "", "forward"), 150, vmax, 0.2237575)
    assert fwd == pytest.approx((vmax * 150 / 200, 0.0, 0.0))
    diag = twist_for(Intent("move", "", "forward_left"), 200, vmax, 0.2237575)
    assert abs(diag[0]) + abs(diag[1]) == pytest.approx(vmax)                   # bánh nhanh nhất = tốc độ slider, không vượt
    turn = twist_for(Intent("turn", "", "right"), 200, vmax, 0.2237575)
    assert turn[2] == pytest.approx(-vmax / 0.2237575)
    assert stop_clearance_for(None) == pytest.approx(0.30)
    assert stop_clearance_for(0.12) == pytest.approx(0.30)
    assert stop_clearance_for(0.25) == pytest.approx(0.43)


def test_adr035_faster_needs_more_clearance():
    offset = 1.0 - path_clearance(np.array([[1.0, 0.0]]), (1.0, 0.0))     # tâm robot → mép thân trước
    pts = np.array([[offset + 0.36, 0.0]])               # vật cách mép thân 0.36 m phía trước
    it = Intent("move", "", "forward")
    it.distance_m = 1.0
    assert motion_blocked(it, pts, False, 0.12) == ""
    assert "chắn" in motion_blocked(it, pts, False, 0.25)


def test_camera_frame_attached_as_small_jpeg(monkeypatch):
    """2026-11-19: Robot Mecanum luôn nhìn camera — khung mới nhất thu 448×336 gửi kèm; không có camera ⇒ None (chỉ chữ)."""
    import base64
    import io
    import cv2
    from mecanum_ai import ai_assistant_node as node_mod
    frame = np.full((480, 640, 3), 120, np.uint8)
    jpg = cv2.imencode(".jpg", frame)[1].tobytes()

    class Fake:
        snapshot_url = "http://127.0.0.1:1/snapshot"

    monkeypatch.setattr(node_mod.urllib.request, "urlopen", lambda *a, **k: io.BytesIO(jpg))
    b64 = node_mod.AiAssistantNode.camera_frame_b64(Fake())
    img = cv2.imdecode(np.frombuffer(base64.b64decode(b64), np.uint8), cv2.IMREAD_COLOR)
    assert img.shape[:2] == (336, 448)

    def down(*a, **k):
        raise OSError("hub tắt")
    monkeypatch.setattr(node_mod.urllib.request, "urlopen", down)
    assert node_mod.AiAssistantNode.camera_frame_b64(Fake()) is None


def test_lidar_view_and_summary_without_yolo_objects():
    """2026-11-19: khoảng cách LiDAR trong khung camera có cả khi YOLO không thấy vật; d tính từ mũi xe (x − 0.19)."""
    from mecanum_ai.scene_geometry import lidar_summary_vi, lidar_view
    from mecanum_ai.ai_intent import scene_context
    u = np.array([50.0, 300.0, 330.0, 600.0])
    v = np.full(4, 300.0)
    pts = np.array([[1.04, 0.3, 0.0], [1.01, 0.0, 0.0], [1.20, -0.05, 0.0], [1.45, -0.3, 0.0]])
    view = lidar_view(u, v, pts, 640)
    assert view["count"] == 4 and view["nearest"]["d"] == 0.82 and view["nearest"]["side"] == "giữa"
    assert view["thirds"] == {"trái": 0.85, "giữa": 0.82, "phải": 1.26}
    text = lidar_summary_vi(view)
    assert "0.82 m" in text and "mũi xe" in text
    assert "không có điểm" in lidar_summary_vi(lidar_view([], [], np.zeros((0, 3)), 640))
    scene = {"summary": "Phía trước không nhận ra vật nào.", "objects": [], "lidar": view, "lidar_summary": text}
    ctx = scene_context(scene, 0.2)
    assert "0.82 m" in ctx and "không nhận ra vật nào" not in ctx and "LiDAR có thấy vật" in ctx
    assert "không phát hiện vật nào" in scene_context({**scene, "raw_detections": 0}, 0.2)
    assert "có detection nhưng chưa xác nhận" in scene_context({**scene, "raw_detections": 2}, 0.2)


def test_camera_questions_use_sensor_but_technical_camera_chat_does_not():
    assert needs_obstacle_context("camera thấy gì phía trước")
    assert needs_obstacle_context("YOLO đang nhìn thấy vật thể gì")
    assert needs_obstacle_context("nhìn vào khung ảnh camera và cho tôi biết có gì")
    assert not needs_obstacle_context("camera của bạn là gì")
    assert not needs_obstacle_context("YOLO của bạn chạy model nào")


def test_scene_status_context_distinguishes_no_detection_from_filtered():
    """ADR-110: raw=0 là YOLO không thấy; raw>0 + objects=0 là có detection nhưng chưa xác nhận."""
    empty = scene_status_context({"raw_detections": 1, "prefilter_detections": 1,
                                  "confirmed_detections": 1, "objects": 1, "model_ms": 9.0}, 0.2)
    assert "1 detection thô" in empty and "1 qua prefilter" in empty
    assert "1 xác nhận" in empty and "1 vật" in empty and "YOLO 9 ms" in empty
    none = scene_status_context({"raw_detections": 0, "objects": 0}, 0.2)
    assert "không phát hiện vật nào" in none
    filtered = scene_status_context({"raw_detections": 3, "objects": 0}, 0.2)
    assert "có detection nhưng chưa qua lọc" in filtered
    assert scene_status_context({"raw_detections": 3}, 9.0) == ""       # status cũ ⇒ không dùng


def test_lidar_clearance_around_body():
    from mecanum_ai.ai_context import lidar_clearance, lidar_clearance_text
    pts = np.array([[1.0, 0.02], [0.0, 0.60], [-0.5, 0.0], [2.0, 1.5]])      # trước 1 m, trái 0.6 m, sau 0.5 m; điểm chéo bỏ qua
    c = lidar_clearance(pts)
    assert c == {"trước": 0.81, "trái": 0.46, "phải": None, "sau": 0.31}
    t = lidar_clearance_text(c)
    assert "trước 0.81 m" in t and "phải trống" in t


def test_nav_event_monitor_detour_obstacle_person_adr041():
    from mecanum_ai.ai_context import NavEventMonitor
    m = NavEventMonitor(cooldown_s=10.0)
    assert m.plan(3.0, 0.0) == []                       # đường đầu tiên
    assert m.plan(2.8, 1.0) == []                       # đi gần đích ⇒ ngắn lại, im
    ev = m.plan(4.2, 2.0)                               # +1.4 m (+50 %) ⇒ đổi đường vòng
    assert ev and ev[0][0] == "detour" and "1.4 mét" in ev[0][1]
    assert m.plan(5.6, 3.0) == []                       # trong 10 s ⇒ không nói lại
    scene = {"person_near": True, "objects": [{"label": "suitcase", "label_vi": "vali", "x_m": 0.9, "y_m": 0.1,
                                                "distance_m": 0.9, "certain": True},
                                               {"label": "chair", "x_m": 1.0, "y_m": 1.2, "certain": True}]}
    kinds = [k for k, _ in m.scene(scene, 20.0)]
    assert kinds == ["person", "ahead"]
    assert "vali" in m.scene(scene, 40.0)[1][1]
    assert m.scene(scene, 41.0) == []
    assert m.scene({"objects": [{"label": "chair", "x_m": 1.0, "y_m": 1.2, "certain": True}]}, 99.0) == []   # ngoài lối đi


def test_fuse_obstacles_front_camera_lidar_rest_lidar_only():
    """2026-11-19: phía trước = LiDAR + camera xác nhận; trái/phải/sau/góc = chỉ LiDAR (camera chỉ nhìn phía trước)."""
    from mecanum_ai.ai_context import depth_front_clearance, fuse_obstacles, lidar_corners
    lidar = {"trước": 0.82, "trái": 0.63, "phải": 0.05, "sau": 0.63}
    cam = {"count": 35, "nearest": {"d": 0.82, "u": 400, "v": 300, "side": "giữa"}}
    depth = depth_front_clearance(np.array([[1.0, 0.0, 0.3], [1.02, 0.05, 0.2], [0.5, 0.5, 0.3], [0.6, 0.0, 0.02]]))
    assert depth == 0.81                                         # điểm sàn (z 0.02) và ngoài hành lang bị bỏ
    text = fuse_obstacles(lidar, depth, cam, ["vali"], corners={"trước-trái": None, "trước-phải": 0.4, "sau-trái": None, "sau-phải": None})
    lines = text.split("\n")
    assert "camera CHỈ nhìn phía trước" in lines[0] and "LiDAR 360°" in lines[0]
    assert lines[1].startswith("PHÍA TRƯỚC: có vật") and "0.81 m" in lines[1] and "CHẮC CHẮN" in lines[1] and "vali" in lines[1]
    phai = next(l for l in lines if l.startswith("BÊN PHẢI"))
    assert "BỊ CHẮN" in phai and "0.05 m" in phai and "(LiDAR)" in phai
    assert "0.05" not in lines[1]                                # số bên phải không lẫn vào dòng phía trước
    assert any(l.startswith("GÓC TRƯỚC-PHẢI: HẸP") for l in lines)
    only_cam = fuse_obstacles({"trước": None}, 0.30, None, [])
    assert "chỉ camera thấy" in only_cam and "BỊ CHẮN" in only_cam
    assert "PHÍA TRƯỚC: TRỐNG" in fuse_obstacles({"trước": None}, None, None, [])
    c = lidar_corners(np.array([[0.49, -0.44], [0.5, 0.0], [-0.3, 0.5]]))
    assert c["trước-phải"] == 0.42 and c["trước-trái"] is None and c["sau-trái"] is not None


def test_start_pose_and_freshness_texts_adr042():
    import time
    from mecanum_ai.ai_context import freshness_header, start_pose_text
    start = {"x": 1.0, "y": 2.0, "yaw": 0.0, "time": time.time(), "source": "2D Pose Estimate (RViz)"}
    t = start_pose_text(start, (1.0, 3.0, 0.0))
    assert "(1.00, 2.00)" in t and "2D Pose Estimate" in t and "cách vị trí ban đầu 1.00 m" in t
    assert "đúng vị trí ban đầu" in start_pose_text(start, (1.01, 2.01, 0.0))
    t2 = start_pose_text(None, None, (0.5, 0.0, 0.0), (0.0, 0.0, 0.0))
    assert "chưa đặt" in t2 and "dời 0.50 m" in t2
    h = freshness_header(time.time(), {"LiDAR": 0.12, "camera/YOLO": None})
    assert h.startswith("Thời điểm đo ") and "LiDAR 0.1 s trước" in h and "camera/YOLO không có" in h


def test_vision_gating_only_for_visual_questions_adr099():
    assert needs_vision("phía trước có gì?")
    assert needs_vision("bạn thấy cái ghế màu gì")
    assert needs_vision("nhìn camera giúp mình")
    assert not needs_vision("xin chào")
    assert not needs_vision("bạn đang ở đâu")
    assert not needs_vision("pin còn bao nhiêu")


def test_answer_only_context_gating_adr100():
    assert not needs_obstacle_context("xin chào")
    assert not needs_obstacle_context("bạn là ai")
    assert needs_obstacle_context("phía trước có vật cản không")
    assert needs_obstacle_context("cách cái ghế bao xa")
    assert not needs_map_context("xin chào")
    assert needs_map_context("bạn đang ở đâu")
    assert needs_map_context("điểm đến trạm sạc ở đâu")


def test_ai_does_not_auto_greet_or_auto_warn_adr100():
    from pathlib import Path
    src = (Path(__file__).resolve().parents[1] / "mecanum_ai" / "ai_assistant_node.py").read_text(encoding="utf-8")
    assert "Chào bạn, mình là Robot Mecanum" not in src
    assert 'self.reply("", status="ready")' in src
    assert "MECANUM_AI_NAV_ALERTS" in src
    assert "needs_obstacle_context" in src


def test_fast_reply_for_natural_small_talk_adr105():
    from mecanum_ai.ai_intent import fast_reply
    assert "Xin chào" in fast_reply("xin chào!")
    assert "Robot Mecanum" in fast_reply("bạn là ai")
    assert "Không có gì" in fast_reply("cảm ơn bạn")
    assert "yêu bạn" in fast_reply("yêu robot")
    assert "yêu bạn" in fast_reply("yêu rô bốt")
    assert fast_reply("phía trước có gì") == ""


def test_negative_sensor_question_does_not_request_sensor_context_adr106():
    q = "tôi đang nói chuyện với bạn chứ đâu phải là hỏi về vật cản phía trước"
    assert not needs_obstacle_context(q)
    assert not needs_vision(q)
    assert not needs_map_context(q)
    assert not needs_action(q)
    assert needs_obstacle_context("phía trước có vật cản không")
    assert needs_vision("cái ghế màu gì")
    assert not needs_vision("bạn đang làm cái gì")
