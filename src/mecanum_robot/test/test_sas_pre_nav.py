"""ADR-094 — API nội bộ của Pre-Navigation Map Editor (offline, không ROS runtime)."""

from __future__ import annotations

import base64
import hashlib
import json
from pathlib import Path

import numpy as np
import pytest
import yaml

from mecanum_robot import pre_nav_api


META = {
    "image": "map.pgm",
    "resolution": 0.05,
    "origin": [0.0, 0.0, 0.0],
    "negate": 0,
    "occupied_thresh": 0.65,
    "free_thresh": 0.25,
    "width": 100,
    "height": 80,
}


def _payload(gray: np.ndarray, *, shapes=None, profiles=None) -> dict:
    return {
        "meta": dict(META, width=gray.shape[1], height=gray.shape[0]),
        "map_data_b64": base64.b64encode(gray.astype(np.uint8).tobytes()).decode("ascii"),
        "virtual_shapes": shapes or [],
        "cost_profiles": profiles or {},
        "name": "unit_map",
    }


def _open_map() -> np.ndarray:
    gray = np.full((80, 100), 255, dtype=np.uint8)
    gray[:, 48] = 0            # tường dọc
    gray[40, 30:38] = 205      # ô chưa quét — không được đổi thành trống
    return gray


def test_clean_preserves_unknown_and_reports_diff():
    result = pre_nav_api.apply_clean_operation({
        **_payload(_open_map()),
        "op": "remove_specks",
        "options": {"min_noise_area_cm2": 200},
    })
    assert result["ok"] is True
    out = np.frombuffer(base64.b64decode(result["map_data_b64"]), dtype=np.uint8).reshape(80, 100)
    assert out[40, 30] == 205
    assert result["report"]["op"] == "remove_specks"
    assert "guardrail_ok" in result["report"]


def test_clean_uses_roi_and_can_bypass_guardrail():
    payload = _payload(_open_map())
    payload.update({
        "op": "close_gaps",
        "roi_px": {"x0": 40, "y0": 10, "x1": 60, "y1": 70},
        "no_guard": True,
    })
    result = pre_nav_api.apply_clean_operation(payload)
    assert result["accepted"] is True
    assert result["report"]["no_guard"] is True
    assert result["report"]["roi_px"] == [40, 10, 60, 70]


def test_no_guard_requires_roi_at_api_boundary():
    payload = _payload(_open_map())
    payload.update({"op": "close_gaps", "no_guard": True})
    with pytest.raises(pre_nav_api.PreNavError, match="roi_px"):
        pre_nav_api.apply_clean_operation(payload)


def test_virtual_wkt_roundtrip_matches_plugin_syntax():
    shapes = [
        {"kind": "polygon", "points_world": [[1, 1], [3, 1], [3, 3], [1, 3]],
         "cost": 254, "filled": True, "enabled": True, "name": "no-entry"},
        {"kind": "polyline", "points_world": [[0.5, 0.5], [1.5, 0.5], [2.5, 0.5]],
         "cost": 200, "thickness_m": 0.05, "enabled": True},
        {"kind": "circle", "points_world": [[2, 2]], "radius_m": 0.25,
         "cost": 50, "enabled": True},
    ]
    result = pre_nav_api.validate_request(_payload(_open_map(), shapes=shapes))
    assert result["ok"] is True, result["warnings"]
    assert len(result["forms"]) == 4  # polyline tách thành 2 LINESTRING 2 điểm
    assert any(f.startswith("POLYGON((),") for f in result["forms"])
    assert all("THICKNESS" not in f for f in result["forms"] if f.startswith("POLYGON((),"))
    for form in result["forms"]:
        parsed = pre_nav_api.VirtualShape.parse_form(form)
        assert parsed.cost in pre_nav_api.COST_KEYS


def test_cost_profiles_split_domains_and_validate_mode():
    profiles = pre_nav_api.build_cost_profiles({
        "cost_profiles": {
            "static": {"inflation_radius_m": 0.34, "cost_scaling_factor": 10},
            "dynamic": {"inflation_radius_m": 0.5, "obstacle_range_m": 3},
            "virtual": {"cost_mode": "independent", "inflation_radius_m": 0.25,
                        "cost_scaling_factor": 12},
        }
    })
    assert profiles["static"]["inflation_radius_m"] == 0.34
    assert profiles["dynamic"]["inflation_radius_m"] == 0.5
    assert profiles["dynamic"]["writes_pgm"] is False
    assert profiles["virtual"]["cost_mode"] == "independent"
    assert profiles["virtual"]["cost_levels"] == [254, 253, 200, 50]

    try:
        pre_nav_api.build_cost_profiles({
            "cost_profiles": {"virtual": {"cost_mode": "independent", "inflation_radius_m": 0}}
        })
    except pre_nav_api.PreNavError:
        pass
    else:
        raise AssertionError("independent với radius=0 phải bị từ chối")


def test_clean_noop_preserves_native_unknown_encoding():
    """Map SLAM dùng unknown=147: no-op phải byte-identical, không đổi 147→205."""
    gray = np.full((80, 100), 255, dtype=np.uint8)
    gray[:, 48] = 0
    gray[10:20, 10:20] = 147
    result = pre_nav_api.apply_clean_operation({
        **_payload(gray),
        "op": "remove_specks",
        "options": {"min_noise_area_cm2": 200},
    })
    assert result["ok"] is True
    assert result["report"]["cells_changed"] == 0
    assert base64.b64decode(result["map_data_b64"]) == gray.tobytes()
    assert base64.b64decode(result["proposed_map_data_b64"]) == gray.tobytes()


def test_virtual_polygon_outline_is_open_and_rectangle_honours_filled_false():
    meta = dict(META, width=20, height=20)
    b64 = base64.b64encode(bytes([255]) * 400).decode("ascii")
    payload = {
        "meta": meta,
        "map_data_b64": b64,
        "virtual_shapes": [
            {"kind": "polygon", "points_world": [[1, 1], [3, 1], [2, 3]],
             "cost": 254, "filled": False, "enabled": True, "name": "outline"},
            {"kind": "rectangle", "points_world": [[4, 1], [6, 1], [6, 3], [4, 3]],
             "cost": 200, "filled": False, "enabled": True, "name": "rect-outline"},
        ],
        "cost_profiles": {},
    }
    result = pre_nav_api.validate_request(payload)
    assert result["ok"] is True, result["warnings"]
    assert result["forms"][0].startswith("POLYGON(1 1, 3 1, 2 3, 1 1)")
    assert "[THICKNESS:" in result["forms"][0]
    assert result["forms"][1].startswith("POLYGON(4 1, 6 1, 6 3, 4 3, 4 1)")
    assert not result["forms"][1].startswith("POLYGON((),")


def test_static_cleaning_ui_uses_correct_thin_wall_key_and_outline_default():
    root = Path(__file__).resolve().parents[1] / "mecanum_robot" / "sas_map_editor_web"
    js = (root / "pre_nav.js").read_text(encoding="utf-8")
    assert "target_wall_thickness_cm" in js
    assert js.count("wall_thickness_cm:") == js.count("target_wall_thickness_cm:")
    assert "id: 'pn-z-filled' })" in js
    assert "s.filled = true" not in js
    assert "filled: s.filled === true" in js


def test_save_all_writes_one_stable_map_and_overwrites(tmp_path, monkeypatch):
    maps = tmp_path / "maps"
    maps.mkdir()
    sentinel = maps / "unit_map_pre_nav_existing.yaml"
    sentinel.write_text("giữ nguyên", encoding="utf-8")
    fake_nav2 = tmp_path / "nav2_params.yaml"
    fake_nav2.write_text("unchanged: true\n", encoding="utf-8")
    monkeypatch.setenv("HOME", str(tmp_path))
    monkeypatch.setattr(pre_nav_api, "DEFAULT_NAV2_PARAMS", fake_nav2)

    shapes = [
        {"kind": "polygon", "points_world": [[1, 1], [2, 1], [2, 2]],
         "cost": 254, "filled": True, "enabled": True},
    ]
    profiles = {"virtual": {"cost_mode": "legacy"}}
    payload = _payload(_open_map(), shapes=shapes, profiles=profiles)
    first = pre_nav_api.save_all(payload)
    assert first["ok"] is True, first["warnings"]
    out = Path(first["output_dir"])
    assert out.name == "unit_map_edited"
    assert Path(first["map_yaml"]) == out / "map.yaml"
    assert (out / "map.yaml").is_file() and (out / "map.pgm").is_file()
    assert (out / "virtual_layer_forms.yaml").is_file()
    assert (out / "nav2_cost_profiles.yaml").is_file()
    assert not (out / "map_manifest.json").exists()
    assert not (out / "validation_report.json").exists()

    # ADR-139: lưu lại y hệt ⇒ UNCHANGED, không ghi, không tạo .bak / thư mục mới.
    same = pre_nav_api.save_all({**payload, "target_map_yaml": str(out / "map.yaml")})
    assert same["ok"] is True and same["status"] == "UNCHANGED" and same["files"] == []
    assert not (out / "map.pgm.bak").exists()

    # A second save (map đã sửa) updates the same pair and does not create a timestamp dir.
    edited = _open_map().copy()
    edited[5, 5] = 0
    second = pre_nav_api.save_all({**_payload(edited, shapes=shapes, profiles=profiles),
                                   "target_map_yaml": str(out / "map.yaml")})
    assert second["ok"] is True, second["warnings"]
    assert second["status"] != "UNCHANGED"
    assert Path(second["map_yaml"]) == out / "map.yaml"
    assert len([p for p in maps.iterdir() if p.is_dir()]) == 1
    assert (out / "map.yaml.bak").is_file()
    assert (out / "map.pgm.bak").is_file()
    forms = yaml.safe_load((out / "virtual_layer_forms.yaml").read_text(encoding="utf-8"))
    assert forms["forms"][0].startswith("POLYGON((),")
    assert sentinel.read_text(encoding="utf-8") == "giữ nguyên"
