"""Profile đã LƯU phải đúng giá trị UI, không phải preset recommend."""
import yaml

from mecanum_robot.costmap_profile_loader import apply_costmap_profile


def _params():
    return {
        "global_costmap": {"global_costmap": {"ros__parameters": {
            "footprint": "old",
            "inflation_layer": {"inflation_radius": 0.34, "cost_scaling_factor": 10.0},
        }}},
        "local_costmap": {"local_costmap": {"ros__parameters": {
            "footprint": "old",
            "inflation_layer": {"inflation_radius": 0.34, "cost_scaling_factor": 10.0},
        }}},
        "controller_server": {"ros__parameters": {"FollowPath": {"ObstaclesCritic": {
            "inflation_radius": 0.34, "cost_scaling_factor": 10.0,
        }}}},
        "mecanum_costmap_preview": {"ros__parameters": {
            "robot_radius": 0.14, "inflation_radius": 0.34,
            "local_inflation_radius": 0.34, "mppi_inflation_radius": 0.34,
            "cost_scaling_factor": 10.0,
        }},
    }


def test_custom_profile_overrides_all_three_inflations_and_footprint(tmp_path):
    profile = tmp_path / "room_costmap_profile.yaml"
    profile.write_text(yaml.safe_dump({
        "preset_selected": "Custom",
        "inscribed_radius_m": 0.10,
        "footprint": [[0.12, 0.10], [0.12, -0.10], [-0.12, -0.10], [-0.12, 0.10]],
        "presets": {
            "Gọn (mặc định)": {"inflation_radius_m": 0.16, "cost_scaling_factor": 80.0},
            "Custom": {
                "inscribed_radius_m": 0.10,
                "inflation_radius_m": 0.20,
                "local_inflation_radius_m": 0.15,
                "mppi_inflation_radius_m": 0.18,
                "cost_scaling_factor": 7.0,
                "footprint": [[0.12, 0.10], [0.12, -0.10], [-0.12, -0.10], [-0.12, 0.10]],
            },
        },
    }, sort_keys=False, allow_unicode=True), encoding="utf-8")

    params, warnings = apply_costmap_profile(_params(), str(profile))

    assert not warnings
    g = params["global_costmap"]["global_costmap"]["ros__parameters"]
    l = params["local_costmap"]["local_costmap"]["ros__parameters"]
    m = params["controller_server"]["ros__parameters"]["FollowPath"]["ObstaclesCritic"]
    p = params["mecanum_costmap_preview"]["ros__parameters"]
    assert g["inflation_layer"]["inflation_radius"] == 0.20
    assert l["inflation_layer"]["inflation_radius"] == 0.15
    assert m["inflation_radius"] == 0.18
    assert g["inflation_layer"]["cost_scaling_factor"] == l["inflation_layer"]["cost_scaling_factor"] == 7.0
    assert m["cost_scaling_factor"] == 7.0
    expected = "[[0.1200, 0.1000], [0.1200, -0.1000], [-0.1200, -0.1000], [-0.1200, 0.1000]]"
    assert g["footprint"] == l["footprint"] == expected
    assert p["inflation_radius"] == 0.20
    assert p["local_inflation_radius"] == 0.15
    assert p["mppi_inflation_radius"] == 0.18
    assert p["robot_radius"] == 0.10


def _params_with_scan():
    params = _params()
    params["local_costmap"]["local_costmap"]["ros__parameters"]["obstacle_layer"] = {
        "scan": {"obstacle_max_range": 4.5, "raytrace_max_range": 5.0}}
    return params


def test_dynamic_ranges_from_sas_reach_local_costmap(tmp_path):
    """ADR-150: obstacle_range_m/raytrace_range_m của SAS trước đây bị bỏ qua."""
    profile = tmp_path / "nav2_cost_profiles.yaml"
    profile.write_text(yaml.safe_dump({
        "preset_selected": "Custom",
        "static": {"inflation_radius_m": 0.25, "cost_scaling_factor": 10.0},
        "dynamic": {"inflation_radius_m": 0.24, "cost_scaling_factor": 10.0,
                    "obstacle_range_m": 2.5, "raytrace_range_m": 3.0},
        "presets": {"Custom": {"inflation_radius_m": 0.25, "cost_scaling_factor": 10.0}},
    }), encoding="utf-8")
    params, _w = apply_costmap_profile(_params_with_scan(), str(profile))
    scan = params["local_costmap"]["local_costmap"]["ros__parameters"]["obstacle_layer"]["scan"]
    assert scan["obstacle_max_range"] == 2.5
    assert scan["raytrace_max_range"] == 3.0


def test_raytrace_kept_beyond_obstacle_range_and_missing_keys_untouched(tmp_path):
    profile = tmp_path / "nav2_cost_profiles.yaml"
    profile.write_text(yaml.safe_dump({
        "preset_selected": "Custom",
        "static": {"inflation_radius_m": 0.25, "cost_scaling_factor": 10.0},
        "dynamic": {"obstacle_range_m": 3.0, "raytrace_range_m": 2.0},
        "presets": {"Custom": {"inflation_radius_m": 0.25, "cost_scaling_factor": 10.0}},
    }), encoding="utf-8")
    params, _w = apply_costmap_profile(_params_with_scan(), str(profile))
    scan = params["local_costmap"]["local_costmap"]["ros__parameters"]["obstacle_layer"]["scan"]
    assert scan["obstacle_max_range"] == 3.0 and scan["raytrace_max_range"] == 3.5
    profile.write_text(yaml.safe_dump({
        "preset_selected": "Custom",
        "static": {"inflation_radius_m": 0.25, "cost_scaling_factor": 10.0},
        "presets": {"Custom": {"inflation_radius_m": 0.25, "cost_scaling_factor": 10.0}},
    }), encoding="utf-8")
    params, _w = apply_costmap_profile(_params_with_scan(), str(profile))
    scan = params["local_costmap"]["local_costmap"]["ros__parameters"]["obstacle_layer"]["scan"]
    assert scan["obstacle_max_range"] == 4.5 and scan["raytrace_max_range"] == 5.0
