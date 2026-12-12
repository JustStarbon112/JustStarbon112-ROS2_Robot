"""Toán goal Nav2 thuần (ADR-031) — goal tương đối cho trợ lý AI, hướng từ thao tác kéo trên bản đồ. Có test."""
from __future__ import annotations

import math


def relative_goal(x: float, y: float, yaw: float, distance_m: float, bearing_rad: float = 0.0,
                  yaw_delta_rad: float = 0.0) -> tuple[float, float, float]:
    """Goal trong frame map: dịch ``distance_m`` theo hướng ``bearing_rad`` so với thân robot (+x trước, +y trái),
    hướng cuối = hướng hiện tại + ``yaw_delta_rad`` (chuẩn hoá về [-π, π])."""
    heading = yaw + float(bearing_rad)
    gx = x + float(distance_m) * math.cos(heading)
    gy = y + float(distance_m) * math.sin(heading)
    gyaw = math.atan2(math.sin(yaw + yaw_delta_rad), math.cos(yaw + yaw_delta_rad))
    return gx, gy, gyaw


def body_offset_to_relative(dx: float, dy: float) -> tuple[float, float]:
    """(tiến dx, trái dy) trong thân robot ⇒ (quãng, hướng) cho ``relative_goal``."""
    return math.hypot(dx, dy), math.atan2(dy, dx)


def drag_yaw(x0: float, y0: float, x1: float, y1: float, default: float = 0.0, min_drag_m: float = 0.05) -> float:
    """Hướng từ thao tác nhấn (x0, y0) rồi kéo tới (x1, y1) trên bản đồ (như RViz); kéo quá ngắn ⇒ ``default``."""
    if math.hypot(x1 - x0, y1 - y0) < min_drag_m:
        return default
    return math.atan2(y1 - y0, x1 - x0)


def progress_text(feedback: dict) -> str:
    """Dòng tiến trình dưới bản đồ từ feedback NavigateToPose (ros_bridge._nav_feedback)."""
    parts = ["Nav2: đang tới đích"]
    d = feedback.get("distance_remaining")
    if isinstance(d, (int, float)) and math.isfinite(d):
        parts.append(f"còn {d:.2f} m")
    eta = feedback.get("eta_s")
    if isinstance(eta, (int, float)) and eta > 0:
        parts.append(f"~{eta:.0f} s")
    rec = int(feedback.get("recoveries", 0) or 0)
    if rec:
        parts.append(f"hồi phục {rec} lần")
    return " · ".join(parts)
