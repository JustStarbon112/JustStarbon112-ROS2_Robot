"""ADR-044: MỘT nguồn thông số xe cho cả dự án (tab "Thông số xe" đọc/ghi).

``~/.config/mecanum_robot/vehicle.yaml`` (ngoài repo, như các hiệu chuẩn khác). Thiếu file ⇒ mặc định ``VehicleConfig`` (= config/robot.yaml).
Người dùng: odometry/IK (controller), Nav2 (footprint, vận tốc, gia tốc — sinh lúc bật Nav2), trợ lý AI (tốc độ bánh, nửa sải, thân xe).
Hình học URDF lấy từ CAD (DXF) chỉ để hiển thị/TF ⇒ không đọc từ đây.
"""
from __future__ import annotations

import math
import os
from pathlib import Path

import yaml

from .config import VehicleConfig

# 12 thông số trên tab (đơn vị SI trong file)
DEFAULTS = {
    "mass_kg": VehicleConfig.mass_kg,
    "motor_torque_kgcm": 2.7,
    "ik_torque_utilization": 0.15,
    "wheel_diameter_m": VehicleConfig.wheel_diameter_m,
    "chassis_length_m": VehicleConfig.chassis_length_m,
    "chassis_width_m": VehicleConfig.chassis_width_m,
    "wheelbase_m": VehicleConfig.wheelbase_m,
    "track_width_m": VehicleConfig.track_width_m,
    "encoder_ppr_motor": VehicleConfig.encoder_ppr_motor,
    "gear_ratio": VehicleConfig.gear_ratio,
    "max_motor_rpm": VehicleConfig.max_motor_rpm,
}
FOOTPRINT_MARGIN_M = 0.01      # ADR-025: thân + 1 cm mỗi bên
LATERAL_RATIO = 0.72           # mecanum đi ngang chậm hơn tiến (0.18 / 0.25 đang dùng)
GRAVITY = 9.80665


def store_path() -> Path:
    return Path(os.environ.get("MECANUM_VEHICLE_FILE", "~/.config/mecanum_robot/vehicle.yaml")).expanduser()


def load(path: Path | None = None) -> dict:
    values = dict(DEFAULTS)
    try:
        data = yaml.safe_load((path or store_path()).read_text(encoding="utf-8")) or {}
    except (OSError, yaml.YAMLError):
        data = {}
    for key in DEFAULTS:
        try:
            v = float(data[key])
            if math.isfinite(v) and v > 0:
                values[key] = v
        except (KeyError, TypeError, ValueError):
            pass
    return values


def save(values: dict, path: Path | None = None) -> bool:
    merged = load(path)
    for key in DEFAULTS:
        if key in values:
            v = float(values[key])
            if not (math.isfinite(v) and v > 0):
                raise ValueError(f"{key} phải > 0")
            merged[key] = v
    p = path or store_path()
    try:
        p.parent.mkdir(parents=True, exist_ok=True)
        tmp = p.with_suffix(".tmp")
        tmp.write_text("# ADR-044: thông số xe (tab Thông số xe) — dùng cho odometry, Nav2, AI\n"
                       + yaml.safe_dump(merged, sort_keys=False, allow_unicode=True), encoding="utf-8")
        tmp.replace(p)
        return True
    except OSError:
        return False


def derived(values: dict | None = None) -> dict:
    """Đại lượng suy ra cho các thuật toán."""
    v = dict(DEFAULTS if values is None else values)
    r = v["wheel_diameter_m"] / 2.0
    v_max = v["max_motor_rpm"] * 2.0 * math.pi * r / 60.0
    half_span = (v["wheelbase_m"] + v["track_width_m"]) / 2.0
    torque_nm = v["motor_torque_kgcm"] * GRAVITY / 100.0
    return {
        "wheel_radius_m": r,
        "max_wheel_speed_mps": v_max,
        "max_lateral_speed_mps": v_max * LATERAL_RATIO,
        "half_span_m": half_span,
        "max_rotation_radps": v_max / half_span,
        "half_length_m": v["chassis_length_m"] / 2.0 + FOOTPRINT_MARGIN_M,
        "half_width_m": v["chassis_width_m"] / 2.0 + FOOTPRINT_MARGIN_M,
        "max_accel_mps2": 4.0 * torque_nm * v["ik_torque_utilization"] / (r * v["mass_kg"]),
    }


def speed_scale(values: dict | None = None) -> float:
    """Tỉ lệ tốc độ so với xe mặc định (để co giãn các giới hạn đã tinh chỉnh tay mà vẫn giữ nguyên khi thông số chưa đổi)."""
    return derived(values)["max_wheel_speed_mps"] / derived(DEFAULTS)["max_wheel_speed_mps"]


def footprint_string(values: dict | None = None) -> str:
    d = derived(values)
    hl, hw = round(d["half_length_m"], 4), round(d["half_width_m"], 4)
    return f"[[{hl}, {hw}], [{hl}, -{hw}], [-{hl}, -{hw}], [-{hl}, {hw}]]"
