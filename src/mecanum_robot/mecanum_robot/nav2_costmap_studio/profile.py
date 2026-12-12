"""Hồ sơ costmap cho Nav2 Costmap Studio (offline only).

File profile được ghi theo định dạng mà :mod:`costmap_profile_loader` đã đọc sẵn
(``preset_selected`` + ``presets`` + các override whitelist). Studio không tự sửa
``nav2_params.yaml`` khi chưa bật checkbox có xác nhận.

Nguồn tham chiếu:
- Nav2 Humble ``nav2_costmap_2d``: công thức ``252*exp(-k*(d-inscribed))``, cutoff
  ``inflation_radius``, plugin order ``static_layer → inflation_layer``.
- AMR-Mastery ``mechabot_navigation/config/costmap.yaml``: tần số cập nhật/phát
  và ý tưởng global static + local obstacle; resolution vẫn lấy theo map dự án.
"""
from __future__ import annotations

import copy
import shutil
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path
from typing import Any, Mapping

import yaml

from .. import costmap_preview, vehicle_store
from ..costmap_profile_loader import apply_costmap_profile
from ..nav2_vehicle import apply_vehicle_to_nav2

STUDIO_DIR = Path.home() / ".config" / "mecanum_robot" / "nav2_costmap_studio"
ZIP_HYBRID_PRESET_NAME = "Zip Hybrid (k=3.0, r=0.34)"
DEFAULT_PRESET = ZIP_HYBRID_PRESET_NAME

# ADR-073/074: chế độ màu preview. Từ ADR-074 mặc định là palette kép để mọi hình
# Virtual Layer đều khác RViz; RViz-only chỉ còn là lựa chọn tương thích cũ.
PREVIEW_COLOR_MODE_RVIZ = "rviz_only"
PREVIEW_COLOR_MODE_STATIC_RVIZ_VIRTUAL_DISTINCT = "static_rviz_virtual_distinct"
PREVIEW_COLOR_MODES = (
    PREVIEW_COLOR_MODE_RVIZ,
    PREVIEW_COLOR_MODE_STATIC_RVIZ_VIRTUAL_DISTINCT,
)

# Nhãn UI tiếng Việt, giá trị là byte cost Nav2 đưa vào plugin virtual_layer.
COST_CHOICES: tuple[tuple[str, int], ...] = (
    ("Cấm (254) — được inflation như tường", 254),
    ("Cao (200) — chi phí cố định", 200),
    ("Trung bình (120) — chi phí cố định", 120),
    ("Thấp (60) — chi phí cố định", 60),
)

PRESETS: dict[str, dict[str, float]] = {
    ZIP_HYBRID_PRESET_NAME: {
        # Cấu trúc global từ cả 2 zip: static → obstacle → inflation; virtual layer
        # do launch riêng chèn sau static. Giữ k/r đã chốt của dự án, không copy
        # resolution 0.05 của zip — resolution luôn lấy theo map đang mở.
        "inscribed_radius_m": 0.14,
        "inflation_radius_m": 0.34,
        "local_inflation_radius_m": 0.34,
        "mppi_inflation_radius_m": 0.34,
        "cost_scaling_factor": 3.0,
        "virtual_inflation_radius_m": 0.34,
        "virtual_cost_scaling_factor": 3.0,
    },
    "Bảo thủ (k=3.0, r=0.34)": {
        "inscribed_radius_m": 0.14,
        "inflation_radius_m": 0.34,
        "local_inflation_radius_m": 0.34,
        "mppi_inflation_radius_m": 0.34,
        "cost_scaling_factor": 3.0,
        "virtual_inflation_radius_m": 0.34,
        "virtual_cost_scaling_factor": 3.0,
    },
    "Hiện tại (k=10, r=0.34)": {
        "inscribed_radius_m": 0.14,
        "inflation_radius_m": 0.34,
        "local_inflation_radius_m": 0.34,
        "mppi_inflation_radius_m": 0.34,
        "cost_scaling_factor": 10.0,
        "virtual_inflation_radius_m": 0.34,
        "virtual_cost_scaling_factor": 10.0,
    },
    "AMR-Mastery (k=15, r=0.20)": {
        "inscribed_radius_m": 0.14,
        "inflation_radius_m": 0.20,
        "local_inflation_radius_m": 0.20,
        "mppi_inflation_radius_m": 0.20,
        "cost_scaling_factor": 15.0,
        "virtual_inflation_radius_m": 0.20,
        "virtual_cost_scaling_factor": 15.0,
    },
    "Nav2 default (k=3, r=0.55)": {
        "inscribed_radius_m": 0.14,
        "inflation_radius_m": 0.55,
        "local_inflation_radius_m": 0.55,
        "mppi_inflation_radius_m": 0.55,
        "cost_scaling_factor": 3.0,
        "virtual_inflation_radius_m": 0.55,
        "virtual_cost_scaling_factor": 3.0,
    },
}


def footprint_from_vehicle(values: Mapping[str, Any] | None = None) -> list[list[float]]:
    """Footprint từ ``vehicle.yaml`` (khung/2 + 1 cm), khớp ADR-025."""
    derived = vehicle_store.derived(dict(values) if values is not None else vehicle_store.load())
    hl = round(float(derived["half_length_m"]), 4)
    hw = round(float(derived["half_width_m"]), 4)
    return [[hl, hw], [hl, -hw], [-hl, -hw], [-hl, hw]]


def _default_overrides() -> tuple[dict[str, Any], dict[str, Any]]:
    # Tần số lấy theo template AMR-Mastery/Nav2; resolution dự án được ghi đè khi mở map.
    glob = {
        "resolution": 0.0125,
        "update_frequency": 1.0,
        "publish_frequency": 1.0,
        "rolling_window": False,
        "transform_tolerance": 0.5,
        "global_frame": "map",
        "robot_base_frame": "base_link",
    }
    local = {
        "resolution": 0.025,
        "update_frequency": 5.0,
        "publish_frequency": 5.0,
        "rolling_window": True,
        "transform_tolerance": 0.5,
        "global_frame": "odom",
        "robot_base_frame": "base_link",
    }
    return glob, local


@dataclass
class CostmapStudioProfile:
    """Một bản thiết kế costmap do Studio lưu ra."""

    map_yaml: str = ""
    preset_selected: str = DEFAULT_PRESET
    inscribed_radius_m: float = 0.14
    inflation_radius_m: float = 0.34
    local_inflation_radius_m: float = 0.34
    mppi_inflation_radius_m: float = 0.34
    cost_scaling_factor: float = 3.0
    virtual_inflation_radius_m: float = 0.34
    virtual_cost_scaling_factor: float = 3.0
    footprint: list[list[float]] = field(default_factory=footprint_from_vehicle)
    global_costmap: dict[str, Any] = field(default_factory=lambda: _default_overrides()[0])
    local_costmap: dict[str, Any] = field(default_factory=lambda: _default_overrides()[1])
    write_runtime_params: bool = False
    preview_color_mode: str = PREVIEW_COLOR_MODE_STATIC_RVIZ_VIRTUAL_DISTINCT

    @classmethod
    def from_preset(cls, name: str, *, map_yaml: str = "") -> "CostmapStudioProfile":
        preset = dict(PRESETS.get(name) or PRESETS[DEFAULT_PRESET])
        selected = name if name in PRESETS else DEFAULT_PRESET
        glob, local = _default_overrides()
        return cls(map_yaml=map_yaml, preset_selected=selected, **preset,
                   global_costmap=glob, local_costmap=local)

    def chosen(self) -> dict[str, Any]:
        return {
            "inscribed_radius_m": self.inscribed_radius_m,
            "inflation_radius_m": self.inflation_radius_m,
            "local_inflation_radius_m": self.local_inflation_radius_m,
            "mppi_inflation_radius_m": self.mppi_inflation_radius_m,
            "cost_scaling_factor": self.cost_scaling_factor,
            "virtual_inflation_radius_m": self.virtual_inflation_radius_m,
            "virtual_cost_scaling_factor": self.virtual_cost_scaling_factor,
            "footprint": self.footprint,
        }

    def to_dict(self) -> dict[str, Any]:
        chosen = self.chosen()
        presets = {self.preset_selected: chosen, "Custom": dict(chosen)}
        return {
            "studio_version": 1,
            "map_yaml": self.map_yaml,
            "preset_selected": self.preset_selected,
            "presets": presets,
            **chosen,
            "global_costmap": dict(self.global_costmap),
            "local_costmap": dict(self.local_costmap),
            # Chỉ là ý định trong UI; bản thân file profile không tự áp runtime.
            "write_runtime_params": bool(self.write_runtime_params),
            "preview_color_mode": self.preview_color_mode,
        }

    @classmethod
    def from_dict(cls, data: Mapping[str, Any]) -> "CostmapStudioProfile":
        data = dict(data or {})
        selected = str(data.get("preset_selected") or "Custom")
        presets = data.get("presets") or {}
        chosen = dict(presets.get(selected) or presets.get("Custom") or data)
        glob, local = _default_overrides()
        preview_mode = str(data.get("preview_color_mode")
                           or PREVIEW_COLOR_MODE_STATIC_RVIZ_VIRTUAL_DISTINCT)
        if preview_mode not in PREVIEW_COLOR_MODES:
            preview_mode = PREVIEW_COLOR_MODE_STATIC_RVIZ_VIRTUAL_DISTINCT
        return cls(
            map_yaml=str(data.get("map_yaml") or ""),
            preset_selected=selected,
            inscribed_radius_m=float(chosen.get("inscribed_radius_m", 0.14)),
            inflation_radius_m=float(chosen.get("inflation_radius_m", 0.34)),
            local_inflation_radius_m=float(chosen.get("local_inflation_radius_m",
                                                      chosen.get("inflation_radius_m", 0.34))),
            mppi_inflation_radius_m=float(chosen.get("mppi_inflation_radius_m",
                                                     chosen.get("inflation_radius_m", 0.34))),
            cost_scaling_factor=float(chosen.get("cost_scaling_factor", 3.0)),
            virtual_inflation_radius_m=float(chosen.get("virtual_inflation_radius_m",
                                                        chosen.get("inflation_radius_m", 0.34))),
            virtual_cost_scaling_factor=float(chosen.get("virtual_cost_scaling_factor",
                                                         chosen.get("cost_scaling_factor", 3.0))),
            footprint=[list(p) for p in (chosen.get("footprint") or footprint_from_vehicle())],
            global_costmap=dict(data.get("global_costmap") or glob),
            local_costmap=dict(data.get("local_costmap") or local),
            write_runtime_params=bool(data.get("write_runtime_params", False)),
            preview_color_mode=preview_mode,
        )

    def to_preview_params(self) -> costmap_preview.CostmapParams:
        return costmap_preview.CostmapParams(
            inscribed_radius_m=self.inscribed_radius_m,
            inflation_radius_m=self.inflation_radius_m,
            cost_scaling_factor=self.cost_scaling_factor,
            virtual_inflation_radius_m=self.virtual_inflation_radius_m,
            virtual_cost_scaling_factor=self.virtual_cost_scaling_factor,
            footprint=tuple((float(x), float(y)) for x, y in self.footprint),
        )


def write_profile(path: str | Path, profile: CostmapStudioProfile, *, overwrite: bool = False) -> Path:
    """Ghi profile ra file mới theo chuẩn ``costmap_profile_loader``."""
    target = Path(path).expanduser()
    if target.exists() and not overwrite:
        raise FileExistsError(f"Đã tồn tại profile, không ghi đè: {target}")
    target.parent.mkdir(parents=True, exist_ok=True)
    temporary = target.with_name(f".{target.name}.tmp")
    temporary.write_text(
        yaml.safe_dump(profile.to_dict(), allow_unicode=True, sort_keys=False),
        encoding="utf-8",
    )
    temporary.replace(target)
    return target


def read_profile(path: str | Path) -> CostmapStudioProfile:
    source = Path(path).expanduser()
    data = yaml.safe_load(source.read_text(encoding="utf-8")) or {}
    if not isinstance(data, dict):
        raise ValueError(f"Profile không phải mapping: {source}")
    return CostmapStudioProfile.from_dict(data)


def apply_profile_to_nav2_params(params: dict[str, Any], profile_path: str | Path) -> tuple[dict, list[str]]:
    """Thứ tự launch đã chốt: vehicle → profile → (virtual layer ở launch riêng)."""
    out = apply_vehicle_to_nav2(copy.deepcopy(params))
    out, warnings = apply_costmap_profile(out, str(profile_path))
    return out, warnings


def apply_to_nav2_params_file(
    params_path: str | Path,
    profile_path: str | Path,
    *,
    backup_dir: str | Path | None = None,
) -> tuple[Path, list[str]]:
    """Ghi đè ``nav2_params.yaml`` sau khi backup — chỉ gọi khi user đã xác nhận."""
    source = Path(params_path).expanduser().resolve()
    profile = Path(profile_path).expanduser().resolve()
    data = yaml.safe_load(source.read_text(encoding="utf-8")) or {}
    if not isinstance(data, dict):
        raise ValueError(f"nav2 params không phải mapping: {source}")
    updated, warnings = apply_profile_to_nav2_params(data, profile)
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    backup_root = Path(backup_dir).expanduser() if backup_dir else (
        Path.home() / "NAV2_COSTMAP_STUDIO_BACKUP" / stamp
    )
    backup_root.mkdir(parents=True, exist_ok=True)
    shutil.copy2(source, backup_root / source.name)
    temporary = source.with_name(f".{source.name}.tmp")
    temporary.write_text(
        yaml.safe_dump(updated, allow_unicode=True, sort_keys=False), encoding="utf-8"
    )
    temporary.replace(source)
    return source, warnings


def nav2_param_template(profile: CostmapStudioProfile) -> dict[str, Any]:
    """Template tối thiểu để kiểm tra integration, không thay file runtime."""
    footprint = "[" + ", ".join(f"[{x:.4f}, {y:.4f}]" for x, y in profile.footprint) + "]"
    return {
        "global_costmap": {"global_costmap": {"ros__parameters": {
            "footprint": footprint,
            "resolution": float(profile.global_costmap.get("resolution", 0.0125)),
            "update_frequency": float(profile.global_costmap.get("update_frequency", 1.0)),
            "publish_frequency": float(profile.global_costmap.get("publish_frequency", 1.0)),
            "track_unknown_space": True,
            # Spec chung của Nav2 default + AMR-Mastery; virtual layer được launch
            # riêng chèn sau static_layer (không ghi vào nav2_params.yaml ở đây).
            "plugins": ["static_layer", "obstacle_layer", "inflation_layer"],
            "inflation_layer": {
                "inflation_radius": profile.inflation_radius_m,
                "cost_scaling_factor": profile.cost_scaling_factor,
            },
            "obstacle_layer": {
                "enabled": True,
                "observation_sources": "scan",
                "scan": {
                    "topic": "/scan/local",
                    "max_obstacle_height": 2.0,
                    "clearing": True,
                    "marking": True,
                    "data_type": "LaserScan",
                    "raytrace_max_range": 4.0,
                    "raytrace_min_range": 0.0,
                    "obstacle_max_range": 3.0,
                    "obstacle_min_range": 0.0,
                },
            },
        }}},
        "local_costmap": {"local_costmap": {"ros__parameters": {
            "footprint": footprint,
            "resolution": float(profile.local_costmap.get("resolution", 0.025)),
            "plugins": ["obstacle_layer", "inflation_layer"],
            "inflation_layer": {
                "inflation_radius": profile.local_inflation_radius_m,
                "cost_scaling_factor": profile.cost_scaling_factor,
            },
        }}},
        "controller_server": {"ros__parameters": {"FollowPath": {
            "ObstaclesCritic": {
                "inflation_radius": profile.mppi_inflation_radius_m,
                "cost_scaling_factor": profile.cost_scaling_factor,
            },
            "vx_max": 0.5, "vx_min": -0.3, "vy_max": 0.4, "wz_max": 1.0,
        }}},
        "velocity_smoother": {"ros__parameters": {
            "max_velocity": [0.5, 0.4, 1.0], "min_velocity": [-0.3, -0.4, -1.0],
            "max_accel": [1.0, 1.0, 2.0], "max_decel": [-1.0, -1.0, -2.0],
        }},
    }
