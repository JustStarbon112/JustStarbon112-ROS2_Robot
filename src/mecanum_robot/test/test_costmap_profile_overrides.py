"""ADR-061: Global/Local Settings ghi override có whitelist vào profile, không đụng base YAML."""

import yaml

from mecanum_robot.costmap_profile_loader import apply_costmap_profile


def _params() -> dict:
    return {
        "global_costmap": {"global_costmap": {"ros__parameters": {
            "resolution": 0.025, "update_frequency": 5.0,
            "inflation_layer": {"inflation_radius": 0.2, "cost_scaling_factor": 8.0},
        }}},
        "local_costmap": {"local_costmap": {"ros__parameters": {
            "resolution": 0.025, "rolling_window": True,
            "inflation_layer": {"inflation_radius": 0.34, "cost_scaling_factor": 8.0},
        }}},
    }


def test_whitelisted_overrides_applied_unknown_ignored(tmp_path):
    profile = tmp_path / "room_costmap_profile.yaml"
    profile.write_text(yaml.safe_dump({
        "preset_selected": "Custom",
        "presets": {"Custom": {"inflation_radius_m": 0.2, "cost_scaling_factor": 8.1}},
        "global_costmap": {
            "resolution": 0.0125, "update_frequency": 7.0, "evil_key": "ignored"
        },
        "local_costmap": {
            "resolution": 0.02, "rolling_window": False, "plugins": ["evil"]
        },
    }), encoding="utf-8")
    out, warnings = apply_costmap_profile(_params(), str(profile))
    gp = out["global_costmap"]["global_costmap"]["ros__parameters"]
    lp = out["local_costmap"]["local_costmap"]["ros__parameters"]
    assert gp["resolution"] == 0.0125
    assert gp["update_frequency"] == 7.0
    assert "evil_key" not in gp
    assert lp["resolution"] == 0.02
    assert lp["rolling_window"] is False
    assert "plugins" not in lp
    assert any("evil_key" in w for w in warnings)
    assert any("plugins" in w for w in warnings)


def test_width_height_override_preserves_nav2_int_type(tmp_path):
    """Nav2 Humble declares width/height as int; a 6.0 profile must not kill controller_server."""
    params = _params()
    local = params["local_costmap"]["local_costmap"]["ros__parameters"]
    local.update({"width": 6, "height": 6})
    profile = tmp_path / "room_costmap_profile.yaml"
    profile.write_text(yaml.safe_dump({
        "preset_selected": "Custom",
        "presets": {"Custom": {"inflation_radius_m": 0.2, "cost_scaling_factor": 8.1}},
        "local_costmap": {
            "width": 6.0, "height": 6.0, "resolution": 0.02,
        },
    }), encoding="utf-8")
    out, warnings = apply_costmap_profile(params, str(profile))
    lp = out["local_costmap"]["local_costmap"]["ros__parameters"]
    assert lp["width"] == 6 and isinstance(lp["width"], int)
    assert lp["height"] == 6 and isinstance(lp["height"], int)
    assert lp["resolution"] == 0.02 and isinstance(lp["resolution"], float)
