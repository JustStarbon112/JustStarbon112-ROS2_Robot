"""Nav2 Costmap Studio — profile/IO thuần Python, không Qt."""
from __future__ import annotations

import hashlib

import pytest
import yaml

from mecanum_robot.nav2_costmap_studio.profile import (
    DEFAULT_PRESET, CostmapStudioProfile, apply_profile_to_nav2_params,
    apply_to_nav2_params_file, nav2_param_template, read_profile, write_profile,
)


def test_default_preset_is_conservative_k3_r034():
    profile = CostmapStudioProfile.from_preset(DEFAULT_PRESET)
    assert profile.preset_selected == DEFAULT_PRESET
    assert profile.inflation_radius_m == pytest.approx(0.34)
    assert profile.local_inflation_radius_m == pytest.approx(0.34)
    assert profile.mppi_inflation_radius_m == pytest.approx(0.34)
    assert profile.cost_scaling_factor == pytest.approx(3.0)
    assert profile.virtual_cost_scaling_factor == pytest.approx(3.0)
    assert profile.inscribed_radius_m == pytest.approx(0.14)
    assert profile.write_runtime_params is False


def test_write_profile_roundtrip_and_no_overwrite(tmp_path):
    profile = CostmapStudioProfile.from_preset(DEFAULT_PRESET, map_yaml="/tmp/map.yaml")
    profile.global_costmap["update_frequency"] = 2.5
    target = tmp_path / "studio_costmap_profile.yaml"
    write_profile(target, profile)

    data = yaml.safe_load(target.read_text(encoding="utf-8"))
    assert data["preset_selected"] == DEFAULT_PRESET
    assert data["presets"][DEFAULT_PRESET]["cost_scaling_factor"] == pytest.approx(3.0)
    loaded = read_profile(target)
    assert loaded.inflation_radius_m == pytest.approx(0.34)
    assert loaded.global_costmap["update_frequency"] == pytest.approx(2.5)
    assert loaded.map_yaml == "/tmp/map.yaml"

    with pytest.raises(FileExistsError):
        write_profile(target, profile)


def test_profile_loader_integration_keeps_k3_r034(tmp_path):
    profile = CostmapStudioProfile.from_preset(DEFAULT_PRESET)
    path = write_profile(tmp_path / "profile.yaml", profile)
    params, warnings = apply_profile_to_nav2_params(nav2_param_template(profile), path)

    glob = params["global_costmap"]["global_costmap"]["ros__parameters"]
    local = params["local_costmap"]["local_costmap"]["ros__parameters"]
    mppi = params["controller_server"]["ros__parameters"]["FollowPath"]["ObstaclesCritic"]
    assert glob["inflation_layer"]["inflation_radius"] == pytest.approx(0.34)
    assert glob["inflation_layer"]["cost_scaling_factor"] == pytest.approx(3.0)
    assert local["inflation_layer"]["inflation_radius"] == pytest.approx(0.34)
    assert mppi["inflation_radius"] == pytest.approx(0.34)
    assert mppi["cost_scaling_factor"] == pytest.approx(3.0)
    assert not any("không được phép" in item for item in warnings)


def test_runtime_file_write_creates_backup(tmp_path):
    profile = CostmapStudioProfile.from_preset(DEFAULT_PRESET)
    profile_path = write_profile(tmp_path / "profile.yaml", profile)
    params_path = tmp_path / "nav2_params.yaml"
    original = yaml.safe_dump(nav2_param_template(profile), allow_unicode=True, sort_keys=False)
    params_path.write_text(original, encoding="utf-8")
    before = hashlib.sha256(params_path.read_bytes()).hexdigest()

    written, warnings = apply_to_nav2_params_file(
        params_path, profile_path, backup_dir=tmp_path / "backup"
    )
    assert written == params_path
    assert hashlib.sha256(params_path.read_bytes()).hexdigest() != before
    backup = tmp_path / "backup" / "nav2_params.yaml"
    assert backup.read_bytes().decode("utf-8") == original
    assert not any("không được phép" in item for item in warnings)
