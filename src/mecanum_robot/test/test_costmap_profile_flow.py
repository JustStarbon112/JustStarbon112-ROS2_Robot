"""Thông số costmap lưu trong SAS phải tới Nav2 (2026-12-06) + nút Xem costmap trên bản đồ app."""
import json
from pathlib import Path

import yaml

CFG = Path(__file__).resolve().parents[1] / "config"


def _sas_map(tmp_path, radius=0.21):
    out = tmp_path / "maps" / "room_map_edited"
    out.mkdir(parents=True)
    (out / "map.pgm").write_bytes(b"P5\n40 40\n255\n" + bytes([254] * 1600))
    (out / "map.yaml").write_text("image: map.pgm\nresolution: 0.05\norigin: [0, 0, 0]\nnegate: 0\n"
                                  "occupied_thresh: 0.65\nfree_thresh: 0.196\n")
    (out / "nav2_cost_profiles.yaml").write_text(yaml.safe_dump({
        "preset_selected": "Custom",
        "static": {"inflation_radius_m": radius, "cost_scaling_factor": 7.0},
        "dynamic": {"inflation_radius_m": radius, "cost_scaling_factor": 7.0},
    }))
    return out / "map.yaml"


def test_sas_profile_found_and_applied_to_nav2_params(tmp_path, monkeypatch):
    from mecanum_robot import nav2_virtual
    from mecanum_robot.costmap_profile_loader import apply_costmap_profile
    monkeypatch.setattr(nav2_virtual, "META_PATH", tmp_path / "meta.json")      # meta cũ trỏ map khác
    (tmp_path / "meta.json").write_text(json.dumps({"map_yaml": "/elsewhere/map.yaml",
                                                    "costmap_profile": str(tmp_path / "none.yaml")}))
    map_yaml = _sas_map(tmp_path)
    prof = nav2_virtual.preferred_costmap_profile_path(map_yaml)
    assert prof.name == "nav2_cost_profiles.yaml" and prof.is_file()
    params, warnings = apply_costmap_profile(yaml.safe_load((CFG / "nav2_params.yaml").read_text()), str(prof))
    assert not warnings
    assert params["global_costmap"]["global_costmap"]["ros__parameters"]["inflation_layer"]["inflation_radius"] == 0.21
    assert params["global_costmap"]["global_costmap"]["ros__parameters"]["inflation_layer"]["cost_scaling_factor"] == 7.0
    assert params["controller_server"]["ros__parameters"]["FollowPath"]["ObstaclesCritic"]["inflation_radius"] == 0.21


def test_sas_js_marks_cost_settings_dirty_and_loads_saved_profile():
    js = (Path(__file__).resolve().parents[1] / "mecanum_robot" / "sas_map_editor_web" / "pre_nav.js").read_text()
    assert "costSection.addEventListener('input', markCostDirty)" in js
    assert "/api/cost-profile?path=" in js and "loadSavedCostProfile(entryPath)" in js
