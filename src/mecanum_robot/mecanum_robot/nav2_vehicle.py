"""ADR-044: đưa thông số xe (vehicle_store) vào params Nav2 lúc bật Nav2 — không sửa nav2_params.yaml trên đĩa.

Giữ nguyên các giá trị đã tinh chỉnh tay khi thông số xe chưa đổi (xe mặc định ⇒ params y hệt). Đổi thông số ⇒
- footprint local/global = khung/2 + 1 cm (ADR-025),
- vận tốc MPPI + velocity_smoother co giãn theo tốc độ bánh tối đa (rpm × bán kính); quay theo thêm nửa sải xe,
- gia tốc smoother = min(giá trị cấu hình, a_max từ khối lượng × mô-men) — chỉ GIẢM, không tăng,
- inflation ≥ bán kính ngoại tiếp footprint + biên cũ (0.064 m) nếu xe to ra.
"""
from __future__ import annotations

import copy
import math

from . import vehicle_store

INFLATION_EXTRA_M = 0.064          # 0.30 − bán kính ngoại tiếp 0.236 của xe hiện tại (ADR-025)


def apply_vehicle_to_nav2(params: dict, values: dict | None = None) -> dict:
    out = copy.deepcopy(params)
    values = vehicle_store.load() if values is None else values
    d, d0 = vehicle_store.derived(values), vehicle_store.derived(vehicle_store.DEFAULTS)
    s = vehicle_store.speed_scale(values)
    s_rot = s * d0["half_span_m"] / d["half_span_m"]
    fp = vehicle_store.footprint_string(values)
    circ = math.hypot(d["half_length_m"], d["half_width_m"])
    for name in ("local_costmap", "global_costmap"):
        p = out.get(name, {}).get(name, {}).get("ros__parameters")
        if p is None:
            continue
        p["footprint"] = fp
        infl = p.get("inflation_layer")
        if infl and infl.get("inflation_radius", 0) < circ:
            infl["inflation_radius"] = round(circ + INFLATION_EXTRA_M, 3)
    fp_ctrl = out.get("controller_server", {}).get("ros__parameters", {}).get("FollowPath")
    if fp_ctrl:
        for key in ("vx_max", "vx_min", "vy_max"):
            if key in fp_ctrl:
                fp_ctrl[key] = round(float(fp_ctrl[key]) * s, 4)
        if "wz_max" in fp_ctrl:
            fp_ctrl["wz_max"] = round(float(fp_ctrl["wz_max"]) * s_rot, 4)
        oc = fp_ctrl.get("ObstaclesCritic")
        if oc and oc.get("inflation_radius", 0) < circ:
            oc["inflation_radius"] = round(circ + INFLATION_EXTRA_M, 3)
    vs = out.get("velocity_smoother", {}).get("ros__parameters")
    if vs:
        scales = (s, s, s_rot)
        for key in ("max_velocity", "min_velocity"):
            if key in vs:
                vs[key] = [round(float(x) * k, 4) for x, k in zip(vs[key], scales)]
        a = d["max_accel_mps2"]
        if "max_accel" in vs:
            vs["max_accel"] = [min(float(vs["max_accel"][0]), round(a, 3)), min(float(vs["max_accel"][1]), round(a, 3)),
                               float(vs["max_accel"][2])]
        if "max_decel" in vs:
            vs["max_decel"] = [max(float(vs["max_decel"][0]), -round(a, 3)), max(float(vs["max_decel"][1]), -round(a, 3)),
                               float(vs["max_decel"][2])]
    return out
