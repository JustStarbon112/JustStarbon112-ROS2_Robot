"""Dựng **offline simulation** costmap từ occupancy map + hình học ảo.

Module thuần numpy/OpenCV, không Qt. Đây KHÔNG phải costmap Nav2 runtime:
không có TF, scan sống, plugin C++ hay/service nào được gọi. Mọi UI dùng module
này phải hiển thị nhãn ``Offline Simulation — chưa xác minh với Nav2 Runtime``.

Công thức inflation khớp local Nav2 ``inflation_layer.hpp`` (Code-level verified):
``252*exp(-k*(d-inscribed))``; chỉ ô ``LETHAL_OBSTACLE`` (254) làm seed.

Thứ tự lớp mô phỏng đúng global costmap hiện tại của dự án:
``static_layer → (virtual_layer) → inflation_layer``. Không có obstacle_layer
trong global; local costmap có obstacle_layer nhưng không nằm trong ảnh preview
tĩnh (scan sống là việc của runtime).

Lưu ý: lưới ở đây giữ **hướng ảnh** (hàng 0 = trên) để khớp ``QImage`` và map
PGM. Khi so với ``/global_costmap/costmap`` (hàng 0 = dưới) phải flip.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Iterable, Sequence

import cv2
import numpy as np
from scipy import ndimage as ndi
import yaml

from .costmap_palette import rviz_costmap_byte_rgb
from .map_cleanup import FREE, OCCUPIED, UNKNOWN, costmap_levels_from_classes
from .map_coords import MapMeta, world_to_pixel
from .virtual_geometry import VirtualShape

NO_INFORMATION = 255
LETHAL = 254
INSCRIBED = 253

# Chế độ preview offline của tool chỉnh bản đồ. Không phải Nav2 runtime costmap.
PREVIEW_MODES: tuple[str, ...] = (
    "Occupancy Map",
    "Virtual Layer Only",
    "Static + Inflation",
    "Combined Costmap",
    "Inflation Contribution",
)
PREVIEW_MODE_ALIASES = {
    "Occupancy": "Occupancy Map",
    "Virtual Only": "Virtual Layer Only",
    "Inflation": "Static + Inflation",
    "Combined": "Combined Costmap",
}
OFFLINE_LABEL = "Offline Simulation — chưa xác minh với Nav2 Runtime"


def normalize_preview_mode(mode: str) -> str:
    mode = str(mode).strip()
    return PREVIEW_MODE_ALIASES.get(mode, mode)


@dataclass(frozen=True)
class CostmapSources:
    """Mask nguồn cho preview demo static/virtual (ADR-073), không đổi byte cost."""

    static_seed: np.ndarray
    static_inflation: np.ndarray
    virtual_raw: np.ndarray
    virtual_seed: np.ndarray
    virtual_inflation: np.ndarray
    virtual_owner: np.ndarray
    overlap: np.ndarray
    unknown: np.ndarray


def source_mask_stats(sources: CostmapSources) -> dict[str, int]:
    """Đếm ô theo nguồn để legend UI tách static inflation / virtual inflation."""
    return {
        "static_seed_cells": int(np.count_nonzero(sources.static_seed)),
        "static_inflation_cells": int(np.count_nonzero(sources.static_inflation)),
        "virtual_raw_cells": int(np.count_nonzero(sources.virtual_raw)),
        "virtual_seed_cells": int(np.count_nonzero(sources.virtual_seed)),
        "virtual_inflation_cells": int(np.count_nonzero(sources.virtual_inflation)),
        "overlap_cells": int(np.count_nonzero(sources.overlap)),
    }


@dataclass(frozen=True)
class CostmapParams:
    inscribed_radius_m: float = 0.14
    # 2026-11-22: bộ mới theo Bước 0 — cyan:gradient ≈ 1:1..1:1.2, mép ngoài còn xanh tím rõ.
    inflation_radius_m: float = 0.34
    cost_scaling_factor: float = 10.0
    # ADR-063: nguồn ảo có bộ inflation riêng (Offline Preview). Runtime Nav2 chưa tách.
    # None = kế thừa static, giữ tương thích với CostmapParams cũ chỉ truyền inflation_radius_m.
    virtual_inflation_radius_m: float | None = None
    virtual_cost_scaling_factor: float | None = None
    inflate_unknown: bool = False
    footprint: tuple[tuple[float, float], ...] = (
        (0.19, 0.14), (0.19, -0.14), (-0.19, -0.14), (-0.19, 0.14)
    )
    mismatches: tuple[str, ...] = ()

    def __post_init__(self) -> None:
        if self.virtual_inflation_radius_m is None:
            object.__setattr__(self, "virtual_inflation_radius_m", float(self.inflation_radius_m))
        if self.virtual_cost_scaling_factor is None:
            object.__setattr__(self, "virtual_cost_scaling_factor", float(self.cost_scaling_factor))

    @property
    def circumscribed_radius_m(self) -> float:
        return max(math.hypot(x, y) for x, y in self.footprint)


# Preset costmap (S4). Chỉ thay inflation/k; inscribed vẫn 0.14 m.
ROBOT_CHISEL_PRESET_NAME = "Bảo thủ (Robot & Chisel, k=3.0)"
COSTMAP_PRESETS: dict[str, CostmapParams] = {
    "Giống tác giả": CostmapParams(inflation_radius_m=0.34, cost_scaling_factor=8.09),
    "Gọn (mặc định)": CostmapParams(inflation_radius_m=0.24, cost_scaling_factor=14.35),
    "Tối thiểu": CostmapParams(inflation_radius_m=0.165, cost_scaling_factor=10.0),
    # Bài Robot & Chisel dùng cost_scaling_factor=3.0; giữ robot 0.14 m của dự án.
    ROBOT_CHISEL_PRESET_NAME: CostmapParams(
        inscribed_radius_m=0.14,
        inflation_radius_m=0.34,
        cost_scaling_factor=3.0,
    ),
}


def costmap_preset_names() -> list[str]:
    return list(COSTMAP_PRESETS)


def preset_cost_summary(classes: np.ndarray, resolution: float, params: CostmapParams) -> dict[str, float | int]:
    """Số liệu nhanh để UI hiển thị cùng lúc cost==0 và cost<253."""
    cost, _ = build_cost_grid(classes, resolution, (), params, include_virtual=False)
    total = int(cost.size)
    cost0 = int(np.count_nonzero(cost == 0))
    traversable = int(np.count_nonzero(cost < 253))
    from .map_quality import robot_reachable

    reach = robot_reachable(classes, resolution, float(params.inscribed_radius_m))
    n, _, stats, _ = cv2.connectedComponentsWithStats(reach.astype(np.uint8), connectivity=8)
    regions = int(sum(1 for area in (stats[1:, cv2.CC_STAT_AREA] if n > 1 else [])
                    if area * resolution * resolution >= 0.05))
    largest = float(reach.sum()) * resolution * resolution if regions == 1 else 0.0
    # Largest component area (not just total) for display; recompute quickly.
    if n > 1:
        areas = stats[1:, cv2.CC_STAT_AREA] * resolution * resolution
        big = areas[areas >= 0.05]
        largest = float(big.max()) if big.size else 0.0
    return {
        "cost0_cells": cost0,
        "cost0_m2": cost0 * resolution * resolution,
        "cost0_ratio": cost0 / max(1, total),
        "traversable_lt253_cells": traversable,
        "traversable_lt253_m2": traversable * resolution * resolution,
        "regions": regions,
        "largest_region_m2": largest,
    }


def _find_key(node: Any, key: str, depth: int = 0) -> Any:
    if depth > 8:
        return None
    if isinstance(node, dict):
        if key in node:
            return node[key]
        for value in node.values():
            found = _find_key(value, key, depth + 1)
            if found is not None:
                return found
    elif isinstance(node, list):
        for value in node:
            found = _find_key(value, key, depth + 1)
            if found is not None:
                return found
    return None


def _path_get(node: Any, *keys: str) -> Any:
    """Đọc theo đường dẫn section cụ thể; không fallback first-match."""
    cur = node
    for key in keys:
        if isinstance(cur, dict) and key in cur:
            cur = cur[key]
        else:
            return None
    return cur


def load_costmap_params(path: str | Path | None = None) -> CostmapParams:
    """Đọc footprint + inflation từ ``nav2_params.yaml`` (global costmap)."""
    candidates: list[Path] = []
    if path:
        candidates.append(Path(path).expanduser())
    else:
        try:
            from ament_index_python.packages import get_package_share_directory

            candidates.append(Path(get_package_share_directory("mecanum_robot")) / "config" / "nav2_params.yaml")
        except Exception:  # noqa: BLE001 — ngoài ROS vẫn dùng được
            pass
        candidates.append(Path(__file__).resolve().parents[1] / "config" / "nav2_params.yaml")
    for candidate in candidates:
        if not candidate.is_file():
            continue
        try:
            data = yaml.safe_load(candidate.read_text(encoding="utf-8")) or {}
            footprint_raw = _path_get(data, "global_costmap", "global_costmap", "ros__parameters", "footprint")
            if footprint_raw is None:
                footprint_raw = _path_get(data, "local_costmap", "local_costmap", "ros__parameters", "footprint")
            if footprint_raw is None:
                footprint_raw = _find_key(data, "footprint")
            if isinstance(footprint_raw, str):
                footprint_raw = yaml.safe_load(footprint_raw)
            footprint = tuple((float(p[0]), float(p[1])) for p in footprint_raw) if footprint_raw else None
            # Ưu tiên global costmap, rồi local, rồi MPPI critic, rồi block preview.
            inflation = _path_get(data, "global_costmap", "global_costmap", "ros__parameters", "inflation_layer", "inflation_radius")
            if inflation is None:
                inflation = _path_get(data, "local_costmap", "local_costmap", "ros__parameters", "inflation_layer", "inflation_radius")
            if inflation is None:
                inflation = _path_get(data, "controller_server", "ros__parameters", "FollowPath", "ObstaclesCritic", "inflation_radius")
            if inflation is None:
                inflation = _path_get(data, "mecanum_costmap_preview", "ros__parameters", "inflation_radius")
            if inflation is None:
                inflation = _path_get(data, "mecanum_costmap_preview", "inflation_radius")
            if inflation is None:
                inflation = _find_key(data, "inflation_radius")
            scaling = _path_get(data, "global_costmap", "global_costmap", "ros__parameters", "inflation_layer", "cost_scaling_factor")
            if scaling is None:
                scaling = _path_get(data, "local_costmap", "local_costmap", "ros__parameters", "inflation_layer", "cost_scaling_factor")
            if scaling is None:
                scaling = _path_get(data, "controller_server", "ros__parameters", "FollowPath", "ObstaclesCritic", "cost_scaling_factor")
            if scaling is None:
                scaling = _path_get(data, "mecanum_costmap_preview", "ros__parameters", "cost_scaling_factor")
            if scaling is None:
                scaling = _path_get(data, "mecanum_costmap_preview", "cost_scaling_factor")
            if scaling is None:
                scaling = _find_key(data, "cost_scaling_factor")
            # 2026-11-22: UI cho phép chỉnh robot radius/inscribed độc lập footprint;
            # ưu tiên giá trị đã lưu, fallback sang inscribed suy từ footprint.
            robot_radius = _path_get(data, "mecanum_costmap_preview", "ros__parameters", "robot_radius")
            if robot_radius is None:
                robot_radius = _path_get(data, "mecanum_costmap_preview", "robot_radius")
            if robot_radius is None:
                robot_radius = _find_key(data, "robot_radius")
            if footprint:
                inscribed = (float(robot_radius) if robot_radius is not None else
                             float(min(max(abs(p[0]) for p in footprint), max(abs(p[1]) for p in footprint))))
                return CostmapParams(
                    inscribed_radius_m=inscribed,
                    inflation_radius_m=float(inflation if inflation is not None else 0.34),
                    cost_scaling_factor=float(scaling if scaling is not None else 10.0),
                    footprint=footprint,
                )
        except (OSError, ValueError, TypeError, yaml.YAMLError):
            continue
    return CostmapParams()


def costmap_param_mismatches(current: CostmapParams, path: str | Path | None = None) -> list[str]:
    """So sánh tham số preview hiện tại với nav2_params.yaml (global costmap)."""
    yaml_params = load_costmap_params(path)
    msgs: list[str] = []
    if abs(current.inscribed_radius_m - yaml_params.inscribed_radius_m) > 1e-9:
        msgs.append(f"inscribed {current.inscribed_radius_m:.3f} vs YAML {yaml_params.inscribed_radius_m:.3f}")
    if abs(current.inflation_radius_m - yaml_params.inflation_radius_m) > 1e-9:
        msgs.append(f"inflation {current.inflation_radius_m:.3f} vs YAML {yaml_params.inflation_radius_m:.3f}")
    if abs(current.cost_scaling_factor - yaml_params.cost_scaling_factor) > 1e-9:
        msgs.append(f"scaling {current.cost_scaling_factor:.2f} vs YAML {yaml_params.cost_scaling_factor:.2f}")
    return msgs


def costmap_resolutions(path: str | Path | None = None) -> dict[str, float | None]:
    """Đọc resolution của global/local/MPPI từ nav2_params.yaml (offline)."""
    config_path = (Path(path).expanduser() if path else
                   Path(__file__).resolve().parents[1] / "config" / "nav2_params.yaml")
    result: dict[str, float | None] = {"global": None, "local": None, "mppi": None}
    try:
        data = yaml.safe_load(config_path.read_text(encoding="utf-8")) or {}
    except (OSError, ValueError, TypeError, yaml.YAMLError):
        return result
    result["global"] = _path_get(data, "global_costmap", "global_costmap", "ros__parameters", "resolution")
    result["local"] = _path_get(data, "local_costmap", "local_costmap", "ros__parameters", "resolution")
    result["mppi"] = _path_get(data, "controller_server", "ros__parameters", "FollowPath", "ObstaclesCritic", "costmap_resolution")
    return {key: (float(value) if value is not None else None) for key, value in result.items()}


def costmap_inflation_values(path: str | Path | None = None) -> dict[str, float | None]:
    """Đọc inflation_radius riêng cho global/local/MPPI từ YAML."""
    config_path = (Path(path).expanduser() if path else
                   Path(__file__).resolve().parents[1] / "config" / "nav2_params.yaml")
    values: dict[str, float | None] = {"global": None, "local": None, "mppi": None}
    try:
        data = yaml.safe_load(config_path.read_text(encoding="utf-8")) or {}
    except (OSError, ValueError, TypeError, yaml.YAMLError):
        return values
    values["global"] = _path_get(data, "global_costmap", "global_costmap", "ros__parameters",
                                 "inflation_layer", "inflation_radius")
    values["local"] = _path_get(data, "local_costmap", "local_costmap", "ros__parameters",
                                "inflation_layer", "inflation_radius")
    values["mppi"] = _path_get(data, "controller_server", "ros__parameters", "FollowPath",
                               "ObstaclesCritic", "inflation_radius")
    return {key: (float(value) if value is not None else None) for key, value in values.items()}


def validate_costmap_config(
    current: CostmapParams | None = None,
    *,
    map_resolution: float | None = None,
    path: str | Path | None = None,
) -> list[str]:
    """Kiểm tra cấu hình costmap; trả danh sách cảnh báo, KHÔNG sửa file."""
    issues: list[str] = []
    params = current or load_costmap_params(path)
    if params.inflation_radius_m < params.inscribed_radius_m:
        issues.append(
            f"inflation {params.inflation_radius_m:.3f} m < inscribed "
            f"{params.inscribed_radius_m:.3f} m — planner không có vùng đệm an toàn."
        )
    if params.cost_scaling_factor <= 0:
        issues.append("cost_scaling_factor phải > 0.")
    yaml_params = load_costmap_params(path)
    for message in costmap_param_mismatches(params, path):
        issues.append("Preview khác YAML: " + message)
    resolutions = costmap_resolutions(path)
    if map_resolution and resolutions["global"]:
        ratio = resolutions["global"] / float(map_resolution)
        if not (0.9 <= ratio <= 1.1):
            issues.append(
                f"global_costmap.resolution {resolutions['global']:g} ≠ map {map_resolution:g} m/ô "
                f"(×{ratio:.1f}) — inflation_cells sẽ khác preview; đánh giá riêng, không tự đổi map."
            )
    if (resolutions["global"] and resolutions["mppi"] and
            abs(float(resolutions["global"]) - float(resolutions["mppi"])) > 1e-9):
        issues.append(
            f"global {resolutions['global']:g} vs MPPI {resolutions['mppi']:g} m/ô "
            "— kiểm tra lại critic trước khi tin preview."
        )
    if not issues:
        issues.append("Không phát hiện xung đột cấu hình cơ bản (chưa xác minh runtime).")
    return issues


def _raster_shape(shape: VirtualShape, meta: MapMeta, cost: np.ndarray) -> None:
    """Vẽ một hình vào lưới cost ảnh hướng (max-combine)."""
    if not shape.visible or not shape.enabled:
        return
    color = int(max(1, min(254, shape.cost)))
    pts = [world_to_pixel(x, y, meta) for x, y in shape.points]
    pixel_points = np.array([[int(round(px)), int(round(py))] for px, py in pts], dtype=np.int32)
    if shape.kind == "circle":
        px, py = pts[0]
        radius = max(1, int(round(shape.radius_m / meta.resolution)))
        temp = np.zeros_like(cost, dtype=np.uint8)
        cv2.circle(temp, (int(round(px)), int(round(py))), radius, color, thickness=-1, lineType=cv2.LINE_8)
    elif shape.kind == "line":
        thickness = max(1, int(round(2.0 * shape.thickness_m / meta.resolution)))
        temp = np.zeros_like(cost, dtype=np.uint8)
        cv2.polylines(temp, [pixel_points.reshape(-1, 1, 2)], False, color, thickness=thickness, lineType=cv2.LINE_8)
    elif shape.closed:
        temp = np.zeros_like(cost, dtype=np.uint8)
        cv2.fillPoly(temp, [pixel_points.reshape(-1, 1, 2)], color, lineType=cv2.LINE_8)
    else:
        thickness = max(1, int(round(2.0 * shape.thickness_m / meta.resolution)))
        temp = np.zeros_like(cost, dtype=np.uint8)
        cv2.polylines(temp, [pixel_points.reshape(-1, 1, 2)], False, color, thickness=thickness, lineType=cv2.LINE_8)
    np.maximum(cost, temp.astype(cost.dtype), out=cost)


def _fill_small_components(occupied: np.ndarray, resolution: float, inscribed: float,
                          classes: np.ndarray | None = None) -> np.ndarray:
    """Lấp lỗ nhỏ trong vật thể đặc và nối mảnh vụn nếu cách nhau < 2×inscribed.

    Chỉ xử lý component nhỏ (cột/bàn/vật tròn); không đụng phòng/hành lang lớn.
    """
    occupied = np.asarray(occupied, dtype=bool)
    if not occupied.any():
        return occupied.copy()
    resolution = max(float(resolution), 1e-9)
    background = ~occupied
    labeled, n = ndi.label(background)
    if n == 0:
        return occupied.copy()
    border = np.zeros_like(background)
    border[0, :] = True
    border[-1, :] = True
    border[:, 0] = True
    border[:, -1] = True
    border_labels = set(int(x) for x in labeled[border].tolist()) - {0}
    distance_to_wall = ndi.distance_transform_edt(background) * resolution
    filled = np.zeros_like(occupied)
    for label in range(1, n + 1):
        if label in border_labels:
            continue
        hole = labeled == label
        if not hole.any():
            continue
        if classes is not None:
            hole_classes = np.asarray(classes)[hole]
            if hole_classes.size and not np.all(hole_classes == 0):
                continue
        area_m2 = float(hole.sum()) * resolution * resolution
        if area_m2 > 0.04:
            continue
        if float(distance_to_wall[hole].max()) > float(inscribed) + 1e-9:
            continue
        filled |= hole
    return occupied | filled


def _fill_small_classes(classes: np.ndarray, resolution: float, inscribed: float) -> np.ndarray:
    """Trả classes đã lấp lỗ nhỏ thành OCCUPIED để grid hiệu dụng khớp lethal mask."""
    classes = np.asarray(classes).copy()
    occupied = classes == OCCUPIED
    if not occupied.any():
        return classes
    filled = _fill_small_components(occupied, resolution, inscribed, classes)
    classes[filled & (classes != OCCUPIED)] = OCCUPIED
    return classes


def _build_cost_grid_impl(
    classes: np.ndarray,
    resolution: float,
    shapes: Iterable[VirtualShape] = (),
    params: CostmapParams | None = None,
    origin: Sequence[float] = (0.0, 0.0, 0.0),
    include_virtual: bool = False,
    include_inflation: bool = True,
) -> tuple[np.ndarray, CostmapParams, CostmapSources]:
    """Một nguồn tính cost duy nhất; trả kèm mask nguồn cho preview ADR-073."""
    p = params or CostmapParams()
    if classes.ndim != 2:
        raise ValueError("classes phải là ảnh 2 chiều")
    height, width = classes.shape
    ox, oy = float(origin[0]), float(origin[1])
    yaw = float(origin[2]) if len(origin) > 2 else 0.0
    meta = MapMeta(width, height, resolution, (ox, oy, yaw))
    base = np.zeros((height, width), dtype=np.int16)
    static_seed = classes == OCCUPIED
    base[static_seed] = LETHAL
    base[classes == UNKNOWN] = NO_INFORMATION
    base[classes == FREE] = 0

    # ADR-063: raster virtual vào lưới RIÊNG để không trộn nguồn seed khi inflate.
    virtual_grid = np.zeros_like(base)
    if include_virtual:
        for shape in shapes:
            _raster_shape(shape, meta, virtual_grid)
        base = np.maximum(base, virtual_grid)
    virtual_seed = virtual_grid >= LETHAL

    static_inflate = np.zeros_like(base, dtype=np.int16)
    virtual_inflate = np.zeros_like(base, dtype=np.int16)
    if include_inflation:
        # InflationLayer: seed trên lethal; unknown 255 không inflate (trừ inflate_unknown).
        eligible = (base != NO_INFORMATION) | (p.inflate_unknown & (classes == UNKNOWN))
        for seed, radius, scaling, target in (
            (static_seed, p.inflation_radius_m, p.cost_scaling_factor, static_inflate),
            (virtual_seed, p.virtual_inflation_radius_m, p.virtual_cost_scaling_factor,
             virtual_inflate),
        ):
            if not seed.any():
                continue
            distance = ndi.distance_transform_edt(~seed) * resolution
            inside = eligible & (distance <= p.inscribed_radius_m)
            target[inside] = INSCRIBED
            soft = eligible & (distance > p.inscribed_radius_m) & (distance <= radius)
            if soft.any():
                values = 252.0 * np.exp(-scaling * (distance[soft] - p.inscribed_radius_m))
                target[soft] = np.clip(np.rint(values), 1, 252).astype(np.int16)
        # Combine theo max: không hạ cost cao hơn, và cả hai nguồn cùng đóng góp.
        cost = np.maximum(base, np.maximum(static_inflate, virtual_inflate))
        cost[static_seed] = LETHAL
        cost[virtual_seed] = LETHAL
        if p.inflate_unknown:
            cost[(classes == UNKNOWN) & (cost == LETHAL)] = NO_INFORMATION
    else:
        cost = base

    static_candidate = np.maximum(base * (static_seed | (base == NO_INFORMATION)), static_inflate)
    virtual_candidate = np.maximum(virtual_grid, virtual_inflate)
    # Hòa 254/254 ưu tiên static để tường tĩnh vẫn giữ đúng màu RViz; virtual
    # vẫn thấy qua hatch chồng lấp. Virtual chỉ nhận ô khi cost cao hơn static.
    virtual_owner = (virtual_candidate > 0) & (virtual_candidate > static_candidate)
    sources = CostmapSources(
        static_seed=static_seed,
        static_inflation=static_inflate > 0,
        virtual_raw=virtual_grid > 0,
        virtual_seed=virtual_seed,
        virtual_inflation=virtual_inflate > 0,
        virtual_owner=virtual_owner,
        overlap=(static_seed | (static_inflate > 0)) &
                ((virtual_grid > 0) | (virtual_inflate > 0)),
        unknown=classes == UNKNOWN,
    )
    return cost.astype(np.int16), p, sources


def build_cost_grid(
    classes: np.ndarray,
    resolution: float,
    shapes: Iterable[VirtualShape] = (),
    params: CostmapParams | None = None,
    origin: Sequence[float] = (0.0, 0.0, 0.0),
    include_virtual: bool = False,
    include_inflation: bool = True,
) -> tuple[np.ndarray, CostmapParams]:
    """Trả (lưới cost 0..255 theo hướng ảnh, tham số đã dùng)."""
    cost, p, _ = _build_cost_grid_impl(
        classes, resolution, shapes, params, origin,
        include_virtual=include_virtual, include_inflation=include_inflation,
    )
    return cost, p


def build_cost_grid_with_sources(
    classes: np.ndarray,
    resolution: float,
    shapes: Iterable[VirtualShape] = (),
    params: CostmapParams | None = None,
    origin: Sequence[float] = (0.0, 0.0, 0.0),
    include_virtual: bool = False,
    include_inflation: bool = True,
) -> tuple[np.ndarray, CostmapParams, CostmapSources]:
    """Như ``build_cost_grid`` nhưng trả thêm mask nguồn cho preview demo."""
    return _build_cost_grid_impl(
        classes, resolution, shapes, params, origin,
        include_virtual=include_virtual, include_inflation=include_inflation,
    )


def costmap_cells(radius_m: float, resolution: float) -> int:
    """Số ô tương ứng với bán kính inflation (ceil để không thiếu hàng viền)."""
    return max(1, int(math.ceil(float(radius_m) / max(float(resolution), 1e-9))))


def build_preview_grid(
    classes: np.ndarray,
    resolution: float,
    shapes: Iterable[VirtualShape] = (),
    params: CostmapParams | None = None,
    origin: Sequence[float] = (0.0, 0.0, 0.0),
    mode: str = "Combined Costmap",
) -> tuple[np.ndarray, CostmapParams]:
    """Tạo lưới offline cho các chế độ preview. Mỗi lần gọi tính lại từ đầu.

    Không phải Nav2 runtime costmap.
    """
    mode = normalize_preview_mode(mode)
    if mode not in PREVIEW_MODES:
        raise ValueError(f"Chế độ preview không hợp lệ: {mode}")
    p = params or CostmapParams()
    if classes.ndim != 2:
        raise ValueError("classes phải là ảnh 2 chiều")

    if mode == "Occupancy Map":
        raw = np.zeros(classes.shape, dtype=np.int16)
        raw[classes == FREE] = 0
        raw[classes == UNKNOWN] = NO_INFORMATION
        raw[classes == OCCUPIED] = LETHAL
        return raw, p

    if mode == "Virtual Layer Only":
        raw = np.zeros(classes.shape, dtype=np.int16)
        height, width = classes.shape
        meta = MapMeta(width, height, resolution, (float(origin[0]), float(origin[1]),
                                                   float(origin[2]) if len(origin) > 2 else 0.0))
        for shape in shapes:
            _raster_shape(shape, meta, raw)
        return raw, p

    if mode == "Static + Inflation":
        return build_cost_grid(classes, resolution, shapes, p, origin, include_virtual=False)

    if mode == "Combined Costmap":
        return build_cost_grid(classes, resolution, shapes, p, origin, include_virtual=True)

    # Inflation Contribution: phần cost do inflation tạo ra, không phải Static+Inflation.
    base_cost, _ = build_cost_grid(classes, resolution, shapes, p, origin, include_virtual=True, include_inflation=False)
    full_cost, _ = build_cost_grid(classes, resolution, shapes, p, origin, include_virtual=True, include_inflation=True)
    contrib = np.zeros_like(full_cost)
    inflation_mask = (full_cost > base_cost) & (full_cost < LETHAL)
    contrib[inflation_mask] = full_cost[inflation_mask]
    contrib[full_cost == LETHAL] = LETHAL
    contrib[(full_cost == NO_INFORMATION) & (base_cost == NO_INFORMATION)] = NO_INFORMATION
    return contrib.astype(np.int16), p


def preview_stats(
    classes: np.ndarray,
    resolution: float,
    params: CostmapParams | None = None,
    shapes: Iterable[VirtualShape] = (),
    origin: Sequence[float] = (0.0, 0.0, 0.0),
    mode: str = "Combined",
) -> dict[str, Any]:
    """Số liệu kèm preview: cells, envelope, clearance, cost distribution."""
    from .map_quality import measure_map

    p = params or CostmapParams()
    cost, _ = build_preview_grid(classes, resolution, shapes, p, origin, mode)
    metrics = measure_map(classes, resolution)
    width_m = max(x for x, _ in p.footprint) - min(x for x, _ in p.footprint)
    height_m = max(y for _, y in p.footprint) - min(y for _, y in p.footprint)
    return {
        "mode": mode,
        "resolution_m": float(resolution),
        "inflation_cells": costmap_cells(p.inflation_radius_m, resolution),
        "envelope_width_m": width_m + 2 * p.inflation_radius_m,
        "envelope_height_m": height_m + 2 * p.inflation_radius_m,
        "bottleneck_p20_m": metrics.bottleneck_p20_m,
        "bottleneck_p10_m": metrics.bottleneck_p10_m,
        "clearance_after_inflation_m": max(0.0, metrics.bottleneck_p20_m - 2 * p.inflation_radius_m),
        "free_cells": int(np.count_nonzero(cost == 0)),
        "cost_1_252_cells": int(np.count_nonzero((cost > 0) & (cost < 253))),
        "inscribed_cells": int(np.count_nonzero(cost == INSCRIBED)),
        "lethal_cells": int(np.count_nonzero(cost == LETHAL)),
        "unknown_cells": int(np.count_nonzero(cost == NO_INFORMATION)),
        "offline": True,
    }


def cost_rgb(value: int) -> tuple[int, int, int]:
    """LUT byte 0..255 của RViz `Color Scheme: costmap` (ADR-083).

    Canvas tool chỉnh bản đồ dùng chung bảng màu với `XEM TRƯỚC COSTMAP` của Studio:
    `254` tím, `253` cyan, `1..252` gradient `(v, 0, 255-v)`. ADR-091: đây cũng là
    LUT runtime duy nhất — cloud/mesh/canvas/legend/texture RViz cùng một bảng;
    `costmap_byte_rgb()` pastel chỉ còn làm regression ADR-072/083.
    """
    return rviz_costmap_byte_rgb(value)


def render_cost_grid(cost: np.ndarray, scale: int = 4) -> np.ndarray:
    """Lưới cost → ảnh RGB hướng ảnh, phóng ``scale`` lần bằng nearest (không làm mờ ô)."""
    if cost.ndim != 2:
        raise ValueError("cost phải là ảnh 2 chiều")
    lut = np.zeros((256, 3), dtype=np.uint8)
    for value in range(256):
        lut[value] = cost_rgb(value)
    rgb = lut[np.clip(cost, 0, 255).astype(np.uint8)]
    if scale > 1:
        rgb = cv2.resize(rgb, (rgb.shape[1] * scale, rgb.shape[0] * scale), interpolation=cv2.INTER_NEAREST)
    return np.ascontiguousarray(rgb)


def render_source_preview(
    cost: np.ndarray,
    classes: np.ndarray,
    shapes: Iterable[VirtualShape],
    resolution: float,
    origin: Sequence[float] = (0.0, 0.0, 0.0),
    scale: int = 4,
) -> np.ndarray:
    """Render nguồn chi phí THẬT thành màu dễ phân biệt: static=cyan, virtual=magenta.

    Không làm đổi lưới ``cost``: hàm chỉ tô màu theo nguồn seed. Dùng cho nút
    ``XEM TRƯỚC TOÀN BỘ COSTMAP``; legend đi kèm trong UI.
    """
    cost = np.asarray(cost)
    classes = np.asarray(classes)
    height, width = cost.shape
    meta = MapMeta(width, height, resolution,
                   (float(origin[0]), float(origin[1]), float(origin[2]) if len(origin) > 2 else 0.0))
    virtual_grid = np.zeros((height, width), dtype=np.int16)
    for shape in shapes:
        _raster_shape(shape, meta, virtual_grid)
    virtual_seed = virtual_grid >= LETHAL
    virtual_area = virtual_grid > 0

    rgb = np.empty((height, width, 3), dtype=np.uint8)
    rgb[:] = (245, 245, 245)
    unknown = classes == UNKNOWN
    rgb[unknown] = (205, 205, 205)

    static_lethal = (cost >= LETHAL) & ~virtual_seed
    rgb[static_lethal] = (70, 70, 70)
    rgb[virtual_seed] = (150, 45, 157)

    soft = (cost > 0) & (cost < 253)
    static_soft = soft & ~virtual_area
    virtual_soft = soft & virtual_area
    if static_soft.any():
        t = np.clip((cost[static_soft].astype(np.float32) - 1.0) / 251.0, 0.0, 1.0)
        rgb[static_soft] = np.stack(
            (150 - 80 * t, 230 - 95 * t, 235 - 90 * t), axis=1
        ).astype(np.uint8)
    if virtual_soft.any():
        t = np.clip((cost[virtual_soft].astype(np.float32) - 1.0) / 251.0, 0.0, 1.0)
        rgb[virtual_soft] = np.stack(
            (210 - 90 * t, 120 - 70 * t, 220 - 80 * t), axis=1
        ).astype(np.uint8)
    inscribed = cost == INSCRIBED
    rgb[inscribed & ~virtual_area] = (120, 220, 230)
    rgb[inscribed & virtual_area] = (180, 110, 200)

    if scale > 1:
        rgb = cv2.resize(rgb, (width * scale, height * scale), interpolation=cv2.INTER_NEAREST)
    return np.ascontiguousarray(rgb)


def _shape_overlay(
    classes: np.ndarray,
    meta: MapMeta,
    shapes: Iterable[VirtualShape],
) -> tuple[np.ndarray, np.ndarray]:
    """Raster hoá hình ảo theo hướng ảnh; trả (mask, cost) để overlay lên ảnh style.

    Chỉ dùng cho phần NHÌN. Lưới cost thật vẫn do :func:`build_cost_grid` quyết định.
    """
    mask = np.zeros(classes.shape, dtype=np.uint8)
    level = np.zeros(classes.shape, dtype=np.int16)
    for shape in shapes:
        if not shape.visible or not shape.enabled:
            continue
        temp = np.zeros(classes.shape, dtype=np.uint8)
        _raster_shape(shape, meta, temp)
        hit = temp > 0
        if not hit.any():
            continue
        mask[hit] = 1
        level[hit] = np.maximum(level[hit], int(shape.cost))
    return mask, level


def _levels_with_virtual(
    classes: np.ndarray,
    meta: MapMeta,
    shapes: Iterable[VirtualShape],
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Tạo levels cho ``render_costmap_texture`` + mask/cost overlay.

    Trả về levels theo thứ tự ROS (hàng 0 = y nhỏ), mask overlay theo hướng ảnh
    (hàng 0 = trên) và cost overlay theo hướng ảnh.
    """
    levels = costmap_levels_from_classes(classes)          # ROS order, đã flip
    mask, shape_cost = _shape_overlay(classes, meta, shapes)
    # Hình 254 là lethal thật ⇒ seed inflation. 253/1..252 chỉ overlay, không seed.
    lethal_mask = mask.astype(bool) & (shape_cost >= LETHAL)
    if lethal_mask.any():
        levels[lethal_mask[::-1]] = 100
    return levels, mask, shape_cost


def render_costmap_target(cost: np.ndarray, scale: int = 4, grid_m: float = 0.0) -> np.ndarray:
    """Render ảnh offline DUY NHẤT từ mảng cost đã tính sẵn.

    Không tự tính distance transform, không blur, không skeleton, không cộng dồn
    inflation của lần trước. Mỗi ô cost được tô theo LUT và phóng INTER_NEAREST.
    Giao diện phải ghi nhãn ``OFFLINE_LABEL`` cạnh ảnh này.
    ``grid_m`` giữ để tương thích API cũ nhưng không vẽ lưới.
    """
    return render_cost_grid(np.asarray(cost), scale=scale)


def probe_cost(
    cost: np.ndarray,
    resolution: float,
    x: float,
    y: float,
    *,
    origin: Sequence[float] = (0.0, 0.0, 0.0),
) -> dict[str, Any]:
    """Đọc cost tại một điểm world; trả cả nhãn tiếng Việt để UI hiển thị."""
    from .map_coords import world_to_cell

    meta = MapMeta(cost.shape[1], cost.shape[0], resolution, (float(origin[0]), float(origin[1]), float(origin[2])))
    col, row = world_to_cell(x, y, meta)
    if col < 0 or row < 0:
        return {"cost": None, "label": "ngoài map", "x": x, "y": y}
    value = int(cost[row, col])
    if value == NO_INFORMATION:
        label = "chưa biết (không đi)"
    elif value == LETHAL:
        label = "vật cản / lethal"
    elif value == INSCRIBED:
        label = "inscribed — tâm xe không được vào"
    elif value > 0:
        label = "vùng chi phí (đi được, planner né)"
    else:
        label = "trống"
    return {"cost": value, "label": label, "x": x, "y": y, "col": col, "row": row}


def suggest_cost_scaling(inscribed_radius_m: float, inflation_radius_m: float,
                        edge_cost: float = 50.0) -> float:
    """Gợi ý cost_scaling_factor để cost mép ngoài ≈ edge_cost."""
    gap = float(inflation_radius_m) - float(inscribed_radius_m)
    if gap <= 1e-9 or edge_cost <= 0 or edge_cost >= 252:
        return 10.0
    return float(-np.log(edge_cost / 252.0) / gap)


auto_scaling_hint = suggest_cost_scaling
suggest_scaling = suggest_cost_scaling


def gradient_collapses_early(params: CostmapParams, distance_m: float = 0.02,
                            threshold: float = 5.0) -> bool:
    gap = max(1e-9, float(params.inflation_radius_m) - float(params.inscribed_radius_m))
    cost = 252.0 * np.exp(-params.cost_scaling_factor * distance_m)
    return bool(cost < threshold)


def narrow_gaps(classes: np.ndarray, resolution: float, inscribed: float) -> list[float]:
    """Đo các khe giữa vật cản nhỏ hơn 2×inscribed."""
    occ = (classes == OCCUPIED).astype(np.uint8)
    dist = ndi.distance_transform_edt(~(classes == OCCUPIED)) * resolution
    # khe = khoảng cách giữa hai vật cản: EDT tại trung điểm khe ≈ half-gap.
    skeleton = (classes != OCCUPIED) & (classes != UNKNOWN)
    vals = dist[skeleton]
    gaps = sorted(float(x * 2.0) for x in vals if 0 < x * 2.0 < 2.0 * inscribed + 1e-9)
    return gaps[:20]


def traversable_area_report(cost: np.ndarray, resolution: float) -> dict[str, float]:
    free = int(np.count_nonzero(cost == 0))
    total = int(cost.size)
    return {"free_cells": free, "free_area_m2": free * resolution * resolution,
            "free_ratio": free / max(1, total)}


def costmap_legend() -> list[tuple[str, tuple[int, int, int]]]:
    return [
        ("Trống", cost_rgb(0)),
        ("Chi phí thấp", cost_rgb(20)),
        ("Chi phí cao", cost_rgb(200)),
        ("Inscribed 253", cost_rgb(253)),
        ("Lethal 254", cost_rgb(254)),
        ("Chưa biết 255", cost_rgb(255)),
    ]
