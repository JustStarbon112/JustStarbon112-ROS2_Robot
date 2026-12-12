"""ADR-028: dịch vụ camera Pi đặt thông số ảnh đo được là tốt hơn cho YOLO/depth, và vẫn giữ 640×480 (hiệu chuẩn LiDAR)."""
from pathlib import Path

SERVICE = (Path(__file__).resolve().parents[3] / "pi" / "mecanum-media.service").read_text()


def test_resolution_matches_camera_lidar_calibration():
    assert "--resolution=640x480" in SERVICE          # intrinsics f 627 px theo 640×480 (ADR-014)
    assert "--encoder=NOOP" in SERVICE                # Pi không nén lại ảnh (gateway nhẹ)


def test_image_controls_from_ab_measurement():
    assert "--saturation=256" in SERVICE and "--sharpness=96" in SERVICE
    assert "power_line_frequency=1" in SERVICE and "ExecStartPre=-" in SERVICE   # lỗi v4l2-ctl không chặn stream
