"""Chuyển đổi toạ độ pixel ↔ world cho occupancy map ROS (hỗ trợ origin yaw).

Quy ước ảnh: pixel (0, 0) là góc trên-trái; cột tăng sang phải, hàng tăng xuống.
Quy ước ROS: ``origin`` là góc dưới-trái của ô (0, 0); trục Y hướng lên.

Hai hàm ``pixel_to_world`` / ``world_to_pixel`` dùng cho **con trỏ liên tục**
(không cộng nửa ô). Hai hàm ``cell_to_world`` / ``world_to_cell`` dùng cho
**ô lưới** (cộng nửa ô để lấy tâm ô). Trộn hai loại là nguồn lỗi lệch nửa ô
(6.25 mm ở map 0.0125 m/px) — đủ để hình học ảo lệch tường.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Mapping, Sequence


@dataclass(frozen=True)
class MapMeta:
    """Metadata tối thiểu để đổi toạ độ, giữ nguyên hệ của map ROS."""

    width: int
    height: int
    resolution: float
    origin: tuple[float, float, float] = (0.0, 0.0, 0.0)

    def __post_init__(self) -> None:
        if self.width <= 0 or self.height <= 0:
            raise ValueError("Map width/height phải > 0")
        if not (self.resolution > 0):
            raise ValueError("Map resolution phải > 0")
        if len(self.origin) != 3:
            raise ValueError("origin phải là (x, y, yaw)")


def map_meta_from_config(
    config: Mapping[str, Any], width: int, height: int
) -> MapMeta:
    """Tạo :class:`MapMeta` từ nội dung YAML map_server."""
    origin_raw = config.get("origin", [0.0, 0.0, 0.0])
    if not isinstance(origin_raw, Sequence) or isinstance(origin_raw, (str, bytes)):
        raise ValueError("origin trong YAML map phải là danh sách")
    values = [float(v) for v in origin_raw]
    if len(values) == 2:
        values.append(0.0)
    if len(values) != 3:
        raise ValueError("origin phải có 2 hoặc 3 phần tử")
    return MapMeta(
        width=int(width),
        height=int(height),
        resolution=float(config["resolution"]),
        origin=(values[0], values[1], values[2]),
    )


def _rotate(dx: float, dy: float, yaw: float) -> tuple[float, float]:
    c, s = math.cos(yaw), math.sin(yaw)
    return c * dx - s * dy, s * dx + c * dy


def _rotate_inv(dx: float, dy: float, yaw: float) -> tuple[float, float]:
    c, s = math.cos(yaw), math.sin(yaw)
    return c * dx + s * dy, -s * dx + c * dy


def pixel_to_world(px: float, py: float, meta: MapMeta) -> tuple[float, float]:
    """Đổi pixel liên tục (góc trên-trái) sang world, không cộng nửa ô."""
    ox, oy, yaw = meta.origin
    mx = float(px) * meta.resolution
    my = (meta.height - float(py)) * meta.resolution
    dx, dy = _rotate(mx, my, yaw)
    return ox + dx, oy + dy


def world_to_pixel(x: float, y: float, meta: MapMeta) -> tuple[float, float]:
    """Đổi world sang pixel liên tục (góc trên-trái), không cộng nửa ô."""
    ox, oy, yaw = meta.origin
    mx, my = _rotate_inv(float(x) - ox, float(y) - oy, yaw)
    return mx / meta.resolution, meta.height - my / meta.resolution


def cell_to_world(col: int, row: int, meta: MapMeta) -> tuple[float, float]:
    """Tâm ô lưới ``(col, row)`` (row 0 = trên cùng) sang world."""
    ox, oy, yaw = meta.origin
    mx = (int(col) + 0.5) * meta.resolution
    my = (meta.height - int(row) - 0.5) * meta.resolution
    dx, dy = _rotate(mx, my, yaw)
    return ox + dx, oy + dy


def world_to_cell(x: float, y: float, meta: MapMeta) -> tuple[int, int]:
    """World sang chỉ số ô lưới; trả về ``(-1, -1)`` nếu ngoài map."""
    ox, oy, yaw = meta.origin
    mx, my = _rotate_inv(float(x) - ox, float(y) - oy, yaw)
    col = int(math.floor(mx / meta.resolution))
    row = int(math.floor(meta.height - my / meta.resolution))
    if 0 <= col < meta.width and 0 <= row < meta.height:
        return col, row
    return -1, -1


def world_to_cell_float(x: float, y: float, meta: MapMeta) -> tuple[float, float]:
    """World sang toạ độ ô dạng số thực (dùng cho nội suy / vẽ)."""
    ox, oy, yaw = meta.origin
    mx, my = _rotate_inv(float(x) - ox, float(y) - oy, yaw)
    return mx / meta.resolution, meta.height - my / meta.resolution


def polygon_area_m2(points: Sequence[tuple[float, float]]) -> float:
    """Diện tích polygon theo công thức shoelace (m²)."""
    if len(points) < 3:
        return 0.0
    total = 0.0
    for (x1, y1), (x2, y2) in zip(points, list(points[1:]) + [points[0]]):
        total += x1 * y2 - x2 * y1
    return abs(total) / 2.0


def point_in_polygon(x: float, y: float, points: Sequence[tuple[float, float]]) -> bool:
    """Ray casting; dùng cho preview hình học ảo (không phụ thuộc Qt)."""
    inside = False
    n = len(points)
    if n < 3:
        return False
    j = n - 1
    for i in range(n):
        xi, yi = points[i]
        xj, yj = points[j]
        if (yi > y) != (yj > y):
            x_cross = (xj - xi) * (y - yi) / ((yj - yi) or 1e-12) + xi
            if x < x_cross:
                inside = not inside
        j = i
    return inside
