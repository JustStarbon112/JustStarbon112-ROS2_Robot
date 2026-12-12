"""ADR-091: một LUT RViz/zip duy nhất cho cloud, mesh, texture và preview."""
from __future__ import annotations

import inspect
import struct

from mecanum_robot.costmap_palette import (
    RVIZ_COSTMAP_FREE_STANDIN_RGB,
    RVIZ_COSTMAP_INSCRIBED_RGB,
    RVIZ_COSTMAP_LETHAL_RGB,
    RVIZ_COSTMAP_UNKNOWN_RGB,
    costmap_cloud_payload,
    costmap_cost_rgb,
    costmap_level_rgb,
    costmap_level_to_byte,
    rviz_costmap_byte_rgb,
)
from mecanum_robot.costmap_preview import cost_rgb
from mecanum_robot.costmap_texture import TextureStyle


def test_canonical_alias_is_rviz_zip_lut_and_pastel_is_legacy_only():
    assert costmap_cost_rgb(0) == rviz_costmap_byte_rgb(0) == RVIZ_COSTMAP_FREE_STANDIN_RGB
    assert costmap_cost_rgb(1) == (2, 0, 253)
    assert costmap_cost_rgb(128) == (127, 0, 128)
    assert costmap_cost_rgb(252) == (249, 0, 6)
    assert costmap_cost_rgb(253) == rviz_costmap_byte_rgb(253) == RVIZ_COSTMAP_INSCRIBED_RGB
    assert costmap_cost_rgb(254) == rviz_costmap_byte_rgb(254) == RVIZ_COSTMAP_LETHAL_RGB
    assert costmap_cost_rgb(255) == rviz_costmap_byte_rgb(255) == RVIZ_COSTMAP_UNKNOWN_RGB
    # Regression ADR-072/083: palette pastel cũ vẫn tồn tại nhưng không còn là runtime.
    from mecanum_robot.costmap_palette import costmap_byte_rgb
    assert costmap_byte_rgb(254) == (147, 45, 157)
    assert costmap_byte_rgb(253) == (154, 239, 248)


def test_preview_and_level_colors_share_same_lut():
    for value in (0, 1, 50, 128, 200, 252, 253, 254, 255):
        assert cost_rgb(value) == costmap_cost_rgb(value) == rviz_costmap_byte_rgb(value)
    assert costmap_level_rgb(-1) == RVIZ_COSTMAP_UNKNOWN_RGB
    assert costmap_level_rgb(0) == RVIZ_COSTMAP_FREE_STANDIN_RGB
    assert costmap_level_rgb(99) == RVIZ_COSTMAP_INSCRIBED_RGB
    assert costmap_level_rgb(100) == RVIZ_COSTMAP_LETHAL_RGB


def test_cloud_payload_uses_rviz_lut_per_cell():
    for level, expected in ((100, (255, 0, 255)), (99, (0, 255, 255)),
                            (50, costmap_cost_rgb(costmap_level_to_byte(50)))):
        payload = costmap_cloud_payload([level], 1, 1, 0.05, 0.0, 0.0, 0.0)
        _x, _y, _z, packed = struct.unpack("<fffI", payload)
        assert packed == (expected[0] << 16) | (expected[1] << 8) | expected[2]


def test_mesh_default_palette_is_rviz():
    import numpy as np

    from mecanum_robot.costmap_palette import costmap_mesh_arrays
    from mecanum_robot.costmap_visualizer import mesh_marker

    assert inspect.signature(mesh_marker).parameters["palette"].default == "rviz"
    _xyz, rgba = costmap_mesh_arrays([100, 0], 2, 1, 0.05, 0.0, 0.0, 0.0)
    assert np.allclose(rgba[:, :3], np.array(RVIZ_COSTMAP_LETHAL_RGB) / 255.0)


def test_texture_style_uses_same_lut_anchors():
    assert TextureStyle().free == RVIZ_COSTMAP_FREE_STANDIN_RGB
    assert TextureStyle().unknown == RVIZ_COSTMAP_UNKNOWN_RGB
    assert TextureStyle().cyan == RVIZ_COSTMAP_INSCRIBED_RGB
    assert TextureStyle().wall == RVIZ_COSTMAP_LETHAL_RGB
    assert TextureStyle().band_inner == rviz_costmap_byte_rgb(252)
    assert TextureStyle().band_mid == rviz_costmap_byte_rgb(128)
    assert TextureStyle().band_outer == rviz_costmap_byte_rgb(1)
    assert TextureStyle().band_edge == rviz_costmap_byte_rgb(1)
