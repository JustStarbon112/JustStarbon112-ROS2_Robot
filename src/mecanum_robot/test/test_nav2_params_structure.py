"""nav2_params.yaml phải parse được bởi RCL/YAML trước khi launch Nav2."""
from pathlib import Path

import yaml

PARAMS = Path(__file__).resolve().parents[1] / "config" / "nav2_params.yaml"


def _walk(node, path=()):
    if isinstance(node, dict):
        for key, value in node.items():
            yield path + (str(key),), value
            yield from _walk(value, path + (str(key),))
    elif isinstance(node, list):
        for index, value in enumerate(node):
            yield path + (str(index),), value


def test_nav2_params_has_no_scalar_before_ros_parameters():
    data = yaml.safe_load(PARAMS.read_text(encoding="utf-8")) or {}
    assert "mecanum_costmap_preview" in data
    preview = data["mecanum_costmap_preview"]
    assert "ros__parameters" in preview
    assert float(preview["ros__parameters"]["cost_scaling_factor"]) > 0


def test_each_top_level_section_declares_ros_parameters_somewhere():
    """RCL rejects e.g. `node: {foo: 1}` without `ros__parameters`."""
    data = yaml.safe_load(PARAMS.read_text(encoding="utf-8")) or {}
    for key, value in data.items():
        if key.startswith("/"):
            continue
        assert isinstance(value, dict), f"top-level '{key}' must be a node section"
        any_ros_parameters = any(
            p[-1] == "ros__parameters" and p[0] == key for p, _ in _walk(value)
        ) or any(p[-1] == "ros__parameters" for p, _ in _walk(data.get(key, {})))
        assert any_ros_parameters, f"top-level '{key}' has no ros__parameters section"
