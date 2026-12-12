"""ADR-118 — Pi-side LiDAR cleaning and camera stream reduction.

These tests are pure/static: they run on the laptop CI without a Pi and verify
the data contract before the gateway is deployed.
"""
from __future__ import annotations

import math
from pathlib import Path

from mecanum_robot.scan_throttle import prepare_scan_ranges

REPO = Path(__file__).resolve().parents[3]


def test_filter_disabled_returns_untouched_copy():
    ranges = [1.0, 2.0, 0.2, math.nan, math.inf]
    out = prepare_scan_ranges(
        ranges, 0.0, 0.1, 0.05, 16.0, filter_enabled=False
    )
    assert out == ranges
    assert out is not ranges


def test_filter_removes_isolated_short_spike():
    ranges = [2.0, 2.0, 0.2, 2.0, 2.0]
    out = prepare_scan_ranges(
        ranges, 0.0, 0.1, 0.05, 16.0,
        filter_enabled=True, speckle_distance_m=0.30, speckle_window=2,
    )
    assert len(out) == len(ranges)
    assert math.isnan(out[2])
    assert out[0] == 2.0 and out[4] == 2.0


def test_filter_keeps_a_real_close_edge():
    ranges = [2.0, 2.0, 2.0, 0.3, 0.3]
    out = prepare_scan_ranges(
        ranges, 0.0, 0.1, 0.05, 16.0,
        filter_enabled=True, speckle_distance_m=0.30, speckle_window=2,
    )
    assert out[4] == 0.3
    assert all(not math.isnan(value) for value in out)


def test_filter_clamps_out_of_range_and_keeps_no_return_markers():
    out = prepare_scan_ranges(
        [0.01, 20.0, math.nan, math.inf],
        0.0, 0.1, 0.05, 16.0,
        filter_enabled=True, speckle_distance_m=0.30, speckle_window=2,
    )
    assert out[0] == 16.0
    assert out[1] == 16.0
    assert math.isnan(out[2])
    assert math.isinf(out[3])


def test_media_service_uses_lower_camera_rate_without_changing_quality():
    service = (REPO / "pi" / "mecanum-media.service").read_text(encoding="utf-8")
    assert "--resolution=640x480" in service
    assert "--desired-fps=6" in service
    assert "--saturation=256" in service
    assert "--sharpness=96" in service


def test_hardware_bridge_safety_reads_raw_scan_full():
    source = (REPO / "src" / "mecanum_robot" / "mecanum_robot" / "hardware_bridge.py").read_text(
        encoding="utf-8"
    )
    assert '"/scan_full", self.on_scan' in source
