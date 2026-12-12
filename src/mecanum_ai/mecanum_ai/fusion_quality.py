"""Tóm tắt chất lượng fusion camera + LiDAR cho AI (ADR-107).

Thuần Python, không ROS. AI chỉ đọc bản tóm tắt này; không đọc raw point
cloud/grid và không tự sửa calibration.
"""
from __future__ import annotations


def fusion_warnings(status: dict | None) -> list[str]:
    if not isinstance(status, dict):
        return ["chưa có /camera/depth_3d/status"]
    out: list[str] = []
    if status.get("error"):
        out.append(f"lỗi: {status['error']}")
    if status.get("no_scan"):
        out.append("không ghép được scan LiDAR")
    if status.get("no_fit"):
        out.append("fit scale thất bại")
    if status.get("pair_delta_s") is not None and float(status["pair_delta_s"]) > 0.15:
        out.append(f"lệch thời gian camera–LiDAR {float(status['pair_delta_s']):.2f}s")
    if status.get("rms_rel") is not None and float(status["rms_rel"]) > 0.08:
        out.append(f"RMS fit cao {float(status['rms_rel']):.1%}")
    if status.get("anchors") is not None and int(status["anchors"]) < 12:
        out.append("ít điểm LiDAR anchor")
    if status.get("frame_age_s") is not None and float(status["frame_age_s"]) > 0.5:
        out.append(f"ảnh cũ {float(status['frame_age_s']):.2f}s")
    if status.get("level_reason") in ("imu_stale", "no_imu", "invalid_quaternion"):
        out.append(f"leveling: {status['level_reason']}")
    return out


def summary_vi(status: dict | None) -> str:
    """Một câu ngắn cho prompt AI; không bịa nếu thiếu dữ liệu."""
    if not isinstance(status, dict):
        return "3D fusion: chưa có trạng thái từ node depth_3d."
    bits = []
    if status.get("points") is not None:
        bits.append(f"{int(status['points'])} điểm")
    if status.get("anchors") is not None:
        bits.append(f"{int(status['anchors'])} anchor")
    if status.get("inliers") is not None:
        bits.append(f"{int(status['inliers'])} inlier")
    if status.get("rms_rel") is not None:
        bits.append(f"RMS {float(status['rms_rel']):.1%}")
    if status.get("pair_delta_s") is not None:
        bits.append(f"lệch thời gian {float(status['pair_delta_s']):.2f}s")
    if status.get("leveled") is not None:
        bits.append("leveling " + ("bật" if status.get("leveled") else str(status.get("level_reason", "tắt"))))
    warn = fusion_warnings(status)
    head = "3D fusion: " + (", ".join(bits) if bits else "chưa có số liệu")
    return head + (". Cảnh báo: " + "; ".join(warn) if warn else ". Không thấy cảnh báo.")
