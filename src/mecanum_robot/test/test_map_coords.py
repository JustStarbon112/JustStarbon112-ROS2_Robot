"""Test toạ độ map: pixel ↔ world, origin yaw, tâm ô — không Qt."""
import math

import pytest

from mecanum_robot.map_coords import (
    MapMeta,
    cell_to_world,
    map_meta_from_config,
    pixel_to_world,
    point_in_polygon,
    polygon_area_m2,
    world_to_cell,
    world_to_pixel,
)


def test_roundtrip_with_yaw():
    meta = MapMeta(328, 364, 0.0125, (-0.881, -1.35, math.radians(17.0)))
    for px, py in [(0.0, 0.0), (327.5, 363.5), (120.25, 80.75)]:
        x, y = pixel_to_world(px, py, meta)
        assert world_to_pixel(x, y, meta) == pytest.approx((px, py), abs=1e-9)


def test_cell_center_roundtrip():
    meta = MapMeta(40, 50, 0.05, (1.0, -2.0, math.radians(-3.0)))
    for col, row in [(0, 0), (39, 49), (12, 7)]:
        x, y = cell_to_world(col, row, meta)
        assert world_to_cell(x, y, meta) == (col, row)


def test_pixel_and_cell_differ_by_half_cell():
    meta = MapMeta(10, 10, 0.1)
    x, y = pixel_to_world(2.0, 3.0, meta)
    col, row = world_to_cell(x, y, meta)
    # pixel (2,3) là góc ô; world_to_cell phải trả ô chứa điểm đó (2, 3)
    assert (col, row) == (2, 3)
    cx, cy = cell_to_world(2, 3, meta)
    assert (cx, cy) != pytest.approx((x, y))


def test_map_meta_from_config_accepts_two_element_origin():
    meta = map_meta_from_config({"resolution": 0.05, "origin": [-1.0, 2.0]}, 10, 20)
    assert meta.origin == (-1.0, 2.0, 0.0)


def test_polygon_helpers():
    square = [(0, 0), (1, 0), (1, 1), (0, 1)]
    assert polygon_area_m2(square) == pytest.approx(1.0)
    assert point_in_polygon(0.5, 0.5, square)
    assert not point_in_polygon(1.5, 0.5, square)
