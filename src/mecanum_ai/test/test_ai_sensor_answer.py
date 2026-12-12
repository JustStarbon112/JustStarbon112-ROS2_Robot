"""ADR-108: câu hỏi vật cản dùng camera/YOLO + LiDAR theo mode, không gọi LLM."""
import time
from types import SimpleNamespace

from mecanum_ai.ai_assistant_node import AiAssistantNode


def _dummy(mode="MANUAL", scene=None, points_age=0.2, scene_status=None, status_age=0.2):
    d = SimpleNamespace()
    d.mode = mode
    d.scene = scene
    d.scene_time = time.monotonic()
    d.scene_status = scene_status
    d.scene_status_time = time.monotonic() - status_age
    d.points_time = time.monotonic() - points_age
    d.points = None
    d.lidar_text = lambda: "LiDAR: bên phải có vật cách thân 0.60 m."
    d.nav_state = lambda: {"NAV": "NAV2", "MANUAL": "FREE", "STOP": "STOP"}.get(mode, "UNKNOWN")
    d._mode_prefix = lambda: {"NAV2": "Robot đang chạy Nav2. ", "FREE": "Robot đang ở chế độ tự do. ",
                              "STOP": "Robot đang dừng. ", "UNKNOWN": "Chưa xác định được chế độ điều khiển. "}[d.nav_state()]
    return d


def test_front_yolo_and_distance_is_labelled_with_free_mode():
    scene = {"objects": [{"label_vi": "ghế", "x_m": 1.0, "y_m": 0.0,
                          "distance_m": 0.82, "certain": True}], "lidar": {}}
    text = AiAssistantNode.sensor_answer(_dummy(scene=scene), "phía trước có gì")
    assert "tự do" in text and "ghế" in text and "0.82 m" in text and "82 cm" in text


def test_lidar_only_side_is_not_given_a_name():
    scene = {"objects": [], "lidar": {"nearest": {"d": 0.60}}}
    text = AiAssistantNode.sensor_answer(_dummy(scene=scene), "xung quanh có gì")
    assert "LiDAR" in text and "0.60 m" in text
    assert "ghế" not in text and "người" not in text


def test_no_sensor_does_not_invent_distance():
    text = AiAssistantNode.sensor_answer(_dummy(scene=None, points_age=9.0), "phía trước có gì")
    assert "Chưa có dữ liệu" in text


def test_nav_mode_prefix_comes_from_control_mode():
    scene = {"objects": [{"label_vi": "người", "x_m": 1.0, "y_m": 0.0,
                          "distance_m": 1.2, "certain": True}], "lidar": {}}
    text = AiAssistantNode.sensor_answer(_dummy(mode="NAV", scene=scene), "phía trước có gì")
    assert "Nav2" in text and "người" in text


def test_uncertain_yolo_does_not_name_object():
    scene = {"objects": [{"label_vi": "người", "x_m": 1.0, "y_m": 0.0,
                          "distance_m": 0.7, "certain": False}], "lidar": {}}
    text = AiAssistantNode.sensor_answer(_dummy(scene=scene), "phía trước có gì")
    assert "chưa xác nhận" in text and "0.70 m" in text
    assert "người" not in text


def test_yolo_label_without_3d_is_still_reported():
    """ADR-110: YOLO thấy vật nhưng depth/LiDAR chưa cho x_m/distance_m ⇒ vẫn phải gọi nhãn camera."""
    scene = {"objects": [{"label_vi": "ghế", "x_m": None, "y_m": None,
                          "distance_m": None, "certain": True}], "lidar": {}, "raw_detections": 1}
    text = AiAssistantNode.sensor_answer(_dummy(scene=scene), "phía trước có gì")
    assert "Camera/YOLO thấy ghế" in text and "chưa xác định được khoảng cách 3D" in text
    assert "không thấy" not in text.lower() and "chưa gọi được tên" not in text


def test_yolo_label_without_3d_uses_lidar_but_qualifies_it():
    scene = {"objects": [{"label_vi": "ghế", "distance_m": None, "certain": True}],
             "lidar": {"nearest": {"d": 1.17}}, "raw_detections": 1}
    text = AiAssistantNode.sensor_answer(_dummy(scene=scene), "phía trước có gì")
    assert "Camera/YOLO thấy ghế" in text and "1.17 m" in text
    assert "chưa chắc cùng một vật" in text


def test_raw_detection_zero_says_yolo_did_not_detect():
    scene = {"objects": [], "lidar": {"nearest": {"d": 1.17}}, "raw_detections": 0}
    text = AiAssistantNode.sensor_answer(
        _dummy(scene=scene, scene_status={"raw_detections": 0}), "phía trước có gì")
    assert "Camera/YOLO không phát hiện vật nào" in text and "1.17 m" in text


def test_raw_detection_positive_but_filtered_is_not_called_empty():
    scene = {"objects": [], "lidar": {"nearest": {"d": 0.91}}, "raw_detections": 2}
    text = AiAssistantNode.sensor_answer(
        _dummy(scene=scene, scene_status={"raw_detections": 2}), "phía trước có gì")
    assert "có detection nhưng chưa xác nhận" in text
    assert "không phát hiện" not in text and "không thấy" not in text.lower()


def test_stale_scene_with_fresh_status_reports_camera_state():
    text = AiAssistantNode.sensor_answer(
        _dummy(scene=None, scene_status={"raw_detections": 0}, points_age=0.2), "phía trước có gì")
    assert "Camera/YOLO không phát hiện vật nào" in text and "LiDAR" in text


def test_side_question_never_names_front_yolo_object():
    scene = {"objects": [{"label_vi": "ghế", "distance_m": 0.8, "certain": True}],
             "lidar": {"nearest": {"d": 0.8}}, "raw_detections": 1}
    text = AiAssistantNode.sensor_answer(_dummy(scene=scene), "xung quanh có gì")
    assert "ghế" not in text and "LiDAR" in text
