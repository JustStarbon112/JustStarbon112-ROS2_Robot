"""Áp dụng hồ sơ costmap (nav2_params.proposed/generated) vào params Nav2 lúc launch (S8)."""
from __future__ import annotations

import hashlib
from pathlib import Path
from typing import Any

import yaml


def _set(params: dict[str, Any], path: tuple[str, ...], value: Any) -> bool:
    cur = params
    for key in path[:-1]:
        if not isinstance(cur, dict) or key not in cur:
            return False
        cur = cur[key]
    if isinstance(cur, dict) and path[-1] in cur:
        cur[path[-1]] = value
        return True
    return False


def _get(params: dict[str, Any], path: tuple[str, ...]) -> Any:
    """Đọc giá trị hiện có để giữ kiểu param Nav2 khi áp override."""
    cur = params
    for key in path:
        if not isinstance(cur, dict) or key not in cur:
            return None
        cur = cur[key]
    return cur


def _footprint_text(value: Any) -> str | None:
    """Chuyển footprint dạng list [[x,y], ...] sang chuỗi nav2_params.yaml."""
    if value is None:
        return None
    if isinstance(value, str):
        return value or None
    try:
        points = [(float(p[0]), float(p[1])) for p in value]
    except (TypeError, ValueError, IndexError, KeyError):
        return None
    if not points:
        return None
    return "[" + ", ".join(f"[{x:.4f}, {y:.4f}]" for x, y in points) + "]"


def apply_costmap_profile(params: dict[str, Any], profile_path: str) -> tuple[dict[str, Any], list[str]]:
    """Áp dụng đúng preset người dùng chọn khi LƯU (Custom), không dùng recommend."""
    warnings: list[str] = []
    try:
        path = Path(profile_path).expanduser()
        if not path.is_file():
            warnings.append(f"profile không tồn tại: {path}")
            return params, warnings
        profile = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
        presets = profile.get("presets") or {}
        selected = profile.get("preset_selected") or "Custom"
        chosen = (
            presets.get(selected)
            or presets.get("Custom")
            or presets.get("Gọn (mặc định)")
            or profile
        )
        # ADR-094: profile mới có 3 domain riêng. Profile cũ (flat) vẫn đọc được.
        static_cfg = chosen.get("static") or profile.get("static") or {}
        dynamic_cfg = chosen.get("dynamic") or profile.get("dynamic") or {}
        inflation = static_cfg.get("inflation_radius_m", chosen.get("inflation_radius_m"))
        scaling = static_cfg.get("cost_scaling_factor", chosen.get("cost_scaling_factor"))
        if inflation is None or scaling is None:
            warnings.append("profile thiếu inflation/scaling")
            return params, warnings
        inflation = float(inflation)
        local_inflation = float(dynamic_cfg.get(
            "inflation_radius_m", chosen.get("local_inflation_radius_m", inflation)))
        mppi_inflation = float(dynamic_cfg.get(
            "inflation_radius_m", chosen.get("mppi_inflation_radius_m", local_inflation)))
        scaling = float(scaling)
        dynamic_scaling = float(dynamic_cfg.get("cost_scaling_factor", scaling))
        ok = True
        ok &= _set(params, ("global_costmap", "global_costmap", "ros__parameters", "inflation_layer", "inflation_radius"), inflation)
        ok &= _set(params, ("global_costmap", "global_costmap", "ros__parameters", "inflation_layer", "cost_scaling_factor"), scaling)
        ok &= _set(params, ("local_costmap", "local_costmap", "ros__parameters", "inflation_layer", "inflation_radius"), local_inflation)
        ok &= _set(params, ("local_costmap", "local_costmap", "ros__parameters", "inflation_layer", "cost_scaling_factor"), dynamic_scaling)
        ok &= _set(params, ("controller_server", "ros__parameters", "FollowPath", "ObstaclesCritic", "inflation_radius"), mppi_inflation)
        ok &= _set(params, ("controller_server", "ros__parameters", "FollowPath", "ObstaclesCritic", "cost_scaling_factor"), dynamic_scaling)
        # ADR-150: SAS "dynamic" ranges were saved but never applied, so the local
        # costmap still marked LiDAR hits out to 4.5 m (angle/latency error grows
        # with range). Raytrace stays ≥ obstacle + 0.5 m so stale marks clear.
        scan_path = ("local_costmap", "local_costmap", "ros__parameters", "obstacle_layer", "scan")
        obstacle_range = dynamic_cfg.get("obstacle_range_m")
        if obstacle_range is not None and _get(params, scan_path + ("obstacle_max_range",)) is not None:
            obstacle_range = min(10.0, max(0.5, float(obstacle_range)))
            raytrace = dynamic_cfg.get("raytrace_range_m")
            raytrace = obstacle_range + 0.5 if raytrace is None else float(raytrace)
            raytrace = min(10.5, max(obstacle_range + 0.5, raytrace))
            _set(params, scan_path + ("obstacle_max_range",), obstacle_range)
            if _get(params, scan_path + ("raytrace_max_range",)) is not None:
                _set(params, scan_path + ("raytrace_max_range",), raytrace)
        footprint = _footprint_text(chosen.get("footprint") or profile.get("footprint"))
        if footprint:
            ok &= _set(params, ("global_costmap", "global_costmap", "ros__parameters", "footprint"), footprint)
            ok &= _set(params, ("local_costmap", "local_costmap", "ros__parameters", "footprint"), footprint)
            _set(params, ("mecanum_costmap_preview", "ros__parameters", "footprint"), footprint)
        # ADR-061: optional global/local overrides do UI Settings ghi vào profile.
        # Chỉ áp các key đã được whitelist; plugin order/unknown key bị bỏ qua.
        for scope in ("global_costmap", "local_costmap"):
            overrides = profile.get(scope) or {}
            if not isinstance(overrides, dict):
                warnings.append(f"{scope} override không phải mapping; bỏ qua")
                continue
            allowed = {
                "resolution", "width", "height", "update_frequency",
                "publish_frequency", "rolling_window", "transform_tolerance",
                "global_frame", "robot_base_frame", "footprint",
            }
            for key, value in overrides.items():
                if key not in allowed:
                    warnings.append(f"{scope}.{key} không được phép; bỏ qua")
                    continue
                if key == "footprint":
                    text = _footprint_text(value)
                    if text is None:
                        warnings.append(f"{scope}.footprint không hợp lệ; bỏ qua")
                        continue
                    value = text
                elif key == "rolling_window":
                    value = bool(value)
                elif key in ("global_frame", "robot_base_frame"):
                    value = str(value)
                else:
                    try:
                        numeric = float(value)
                    except (TypeError, ValueError):
                        warnings.append(f"{scope}.{key} không phải số; bỏ qua")
                        continue
                    # Nav2 Humble khai báo width/height là int; ghi 6.0 vào param int
                    # làm controller_server chết ngay (InvalidParameterTypeException).
                    target = (scope, scope, "ros__parameters", key)
                    current = _get(params, target)
                    if isinstance(current, int) and not isinstance(current, bool):
                        value = int(round(numeric))
                    else:
                        value = numeric
                _set(params, (scope, scope, "ros__parameters", key), value)
        # preview block (layout mới có ros__parameters; fallback layout cũ)
        if not _set(params, ("mecanum_costmap_preview", "ros__parameters", "inflation_radius"), inflation):
            _set(params, ("mecanum_costmap_preview", "inflation_radius"), inflation)
        if not _set(params, ("mecanum_costmap_preview", "ros__parameters", "local_inflation_radius"), local_inflation):
            _set(params, ("mecanum_costmap_preview", "local_inflation_radius"), local_inflation)
        if not _set(params, ("mecanum_costmap_preview", "ros__parameters", "mppi_inflation_radius"), mppi_inflation):
            _set(params, ("mecanum_costmap_preview", "mppi_inflation_radius"), mppi_inflation)
        if not _set(params, ("mecanum_costmap_preview", "ros__parameters", "cost_scaling_factor"), scaling):
            _set(params, ("mecanum_costmap_preview", "cost_scaling_factor"), scaling)
        robot_radius = chosen.get("inscribed_radius_m", profile.get("inscribed_radius_m"))
        if robot_radius is not None:
            if not _set(params, ("mecanum_costmap_preview", "ros__parameters", "robot_radius"), float(robot_radius)):
                _set(params, ("mecanum_costmap_preview", "robot_radius"), float(robot_radius))
        if not ok:
            warnings.append("một số section không tìm thấy; đã ghi những section có thể")
        return params, warnings
    except Exception as exc:  # noqa: BLE001
        warnings.append(f"lỗi đọc profile: {exc}")
        return params, warnings


def read_cost_domains(profile_path: str) -> dict[str, dict]:
    """Đọc 3 domain static/dynamic/virtual từ `nav2_cost_profiles.yaml`.

    Dùng cho launch args của virtual layer; KHÔNG tự sửa `nav2_params.yaml`.
    Profile cũ (flat) vẫn trả về đủ khóa để tương thích.
    """
    path = Path(profile_path).expanduser()
    profile = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    static_cfg = dict(profile.get("static") or {})
    dynamic_cfg = dict(profile.get("dynamic") or {})
    virtual_cfg = dict(profile.get("virtual") or {})
    presets = profile.get("presets") or {}
    chosen = presets.get(profile.get("preset_selected") or "Custom") or presets.get("Custom") or {}
    static_cfg.setdefault("inflation_radius_m", chosen.get("inflation_radius_m", 0.34))
    static_cfg.setdefault("cost_scaling_factor", chosen.get("cost_scaling_factor", 10.0))
    dynamic_cfg.setdefault("inflation_radius_m", chosen.get("local_inflation_radius_m", static_cfg["inflation_radius_m"]))
    dynamic_cfg.setdefault("cost_scaling_factor", static_cfg["cost_scaling_factor"])
    virtual_cfg.setdefault("cost_mode", "legacy")
    virtual_cfg.setdefault("inflation_radius_m", 0.0)
    virtual_cfg.setdefault("cost_scaling_factor", static_cfg["cost_scaling_factor"])
    return {"static": static_cfg, "dynamic": dynamic_cfg, "virtual": virtual_cfg}
