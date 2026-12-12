"""Prompt cho bonsai-2 xem map SLAM và đề xuất thông số làm sạch của Nav2 tool chỉnh bản đồ (ADR-036). Thuần, test được."""
from __future__ import annotations

import json

PARAM_HELP = (
    "min_speck_cm2 (0–5000): xoá đốm vật cản nhỏ hơn diện tích này (nhiễu LiDAR, chân người đi qua) — muốn xoá NHIỀU "
    "nhiễu hơn thì TĂNG (vd. 150–400), giữ chi tiết nhỏ thì giảm; "
    "gap_close_cm (0–100): nối khe tường hở nhỏ hơn hoặc bằng (KHÔNG đặt lớn hơn bề rộng cửa thật ~70 cm, nên ≤ 25); "
    "straighten (true/false): nắn tường thẳng theo hướng chính; "
    "angle_tol_deg (1–20): chỉ nắn đoạn lệch hướng chính không quá góc này; "
    "wall_thickness_cm (0–50): độ dày tường tối thiểu đều, 0 = bỏ bước; "
    "fill_unknown_m2 (0–20): lấp lỗ 'chưa biết' kín bên trong vùng trống nhỏ hơn diện tích này; "
    "free_speck_m2 (0–20): vùng trống lạc tách khỏi phòng chính nhỏ hơn ⇒ thành chưa biết."
)


def map_system_prompt() -> str:
    return (
        "Bạn là Robot Mecanum (chính con robot, xưng 'mình'), đang xem bản đồ do mình quét bằng SLAM để chuẩn hoá cho Nav2. "
        "Ảnh là occupancy map sau SLAM: trắng = trống, đen = vật cản/tường, "
        "xám = chưa biết. Nhiệm vụ: nhận xét ngắn chất lượng map bằng tiếng Việt và đề xuất thông số làm sạch theo yêu cầu "
        "người dùng, dựa vào SỐ LIỆU đo được (tin số liệu hơn ấn tượng từ ảnh). Không bịa thêm phòng/đồ vật. "
        "Ưu tiên an toàn cho Nav2: không nối khe rộng bằng cửa, không xoá vật cản thật lớn. "
        f"Thông số: {PARAM_HELP} "
        'Chỉ trả về JSON: {"comment": "<= 3 câu tiếng Việt", "params": {<chỉ các thông số cần đổi>}}'
    )


def map_user_prompt(request: str, stats_text: str, current_params: dict) -> str:
    req = (request or "").strip() or "Hãy làm bản đồ gọn đẹp hơn cho Nav2."
    return (f"Yêu cầu: {req}\n---\nSố liệu map: {stats_text}\n"
            f"Thông số hiện tại: {json.dumps(current_params, ensure_ascii=False)}")
