"""Tab Trợ lý AI (ADR-037): khung "Robot Mecanum đang thấy gì" (ảnh đầu vào YOLO) + bản đồ chuẩn hoá vẽ lại."""
import os

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")


def test_box_mapping_matches_letterbox_and_pipeline_chips():
    from mecanum_robot.ui_widgets import caption_text, pipeline_steps, yolo_box_to_input
    assert yolo_box_to_input([10, 20, 110, 220], [640, 1.0, [0, 80]]) == (10.0, 100.0, 110.0, 300.0)
    assert yolo_box_to_input([0, 0, 1280, 720], [640, 0.5, [0, 140]]) == (0.0, 140.0, 640.0, 500.0)
    scene = {"image_size": [640, 480], "image_quality": "tốt", "quality": {"luma": 58.0, "enhanced": True},
             "yolo_input": [640, 1.0, [0, 80]], "objects": [{"label": "chair"}]}
    steps = pipeline_steps({"gpu": True, "model_ms": 9.4, "raw_detections": 3,
                            "prefilter_detections": 2, "confirmed_detections": 1}, scene)
    assert steps[0] == "640×480" and "tăng sáng (ảnh tối)" in steps
    assert any(s.startswith("letterbox 640") for s in steps) and "YOLO GPU 9 ms" in steps
    assert steps[-1].startswith("3 raw → 2 pre → 1 xác nhận → 1 vật")
    # ADR-110: caption không được nói “YOLO chưa gọi được tên” khi có detection bị lọc.
    filtered = {"objects": [], "raw_detections": 2, "lidar": {"nearest": {"d": 1.1, "side": "giữa"}}}
    assert "có detection nhưng chưa xác nhận" in caption_text(filtered)
    zero = {"objects": [], "raw_detections": 0, "lidar": {"nearest": {"d": 1.1, "side": "giữa"}}}
    assert "YOLO không phát hiện vật nào" in caption_text(zero)


def test_yolo_view_and_map_mirror_render():
    from PyQt5.QtGui import QColor, QImage
    from PyQt5.QtWidgets import QApplication, QWidget
    from mecanum_robot.ui_widgets import MapMirrorView, YoloView
    app = QApplication.instance() or QApplication([])
    view = YoloView()
    view.resize(400, 400)
    img = QImage(640, 640, QImage.Format_RGB888)
    img.fill(QColor(114, 114, 114))
    view.setImage(img)
    view.setScene({"yolo_input": [640, 1.0, [0, 80]], "summary": "ghế cách 1.4 m",
                   "objects": [{"label": "chair", "label_vi": "ghế", "score": 0.8, "box_px": [100, 100, 300, 400],
                                "distance_m": 1.4}]})
    shot = view.grab().toImage()
    assert shot.width() == 400
    source = QWidget()
    source.resize(200, 100)
    source.setStyleSheet("background:#ff0000")
    source.setVisible(True)
    mirror = MapMirrorView(lambda: source)
    mirror.resize(300, 200)
    mirror.refresh()
    assert mirror._pix is not None and mirror._pix.width() == 200
    mirror.grab()
    app.processEvents()


def test_map_mirror_follows_control_tab_visibility():
    """Bản đồ tab AI chỉ hiện khi tab Điều khiển hiện bản đồ (AMCL đã nạp map chọn); ẩn ⇒ chữ hướng dẫn."""
    from PyQt5.QtWidgets import QApplication, QWidget
    from mecanum_robot.ui_widgets import MapMirrorView
    app = QApplication.instance() or QApplication([])
    source = QWidget()
    source.resize(200, 100)
    source.setVisible(False)
    mirror = MapMirrorView(lambda: source, status_text=lambda: "Chọn bản đồ và bật AMCL")
    mirror.resize(300, 200)
    mirror.refresh()
    assert mirror._pix is None and mirror.hidden_text == "Chọn bản đồ và bật AMCL"
    source.setVisible(True)
    mirror.refresh()
    assert mirror._pix is not None
    source.setVisible(False)
    mirror.refresh()
    assert mirror._pix is None
    app.processEvents()
