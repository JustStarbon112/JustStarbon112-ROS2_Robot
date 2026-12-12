"""Phase 2: chế độ preview offline, render từ một nguồn, không cộng dồn inflation."""
import numpy as np
import pytest

from mecanum_robot.costmap_preview import (
    OFFLINE_LABEL,
    PREVIEW_MODES,
    CostmapParams,
    build_cost_grid,
    build_preview_grid,
    costmap_cells,
    costmap_resolutions,
    validate_costmap_config,
    preview_stats,
    render_costmap_target,
)
from mecanum_robot.map_cleanup import FREE, OCCUPIED, UNKNOWN
from mecanum_robot.virtual_geometry import VirtualShape


def _map() -> np.ndarray:
    classes = np.full((120, 160), FREE, dtype=np.uint8)
    classes[50:70, 60:80] = OCCUPIED
    classes[10:16, 10:16] = UNKNOWN
    return classes


def _params() -> CostmapParams:
    return CostmapParams(inflation_radius_m=0.34, cost_scaling_factor=10.0,
                         inscribed_radius_m=0.14)


def test_preview_modes_are_exposed_and_distinct():
    assert PREVIEW_MODES == (
        "Occupancy Map",
        "Virtual Layer Only",
        "Static + Inflation",
        "Combined Costmap",
        "Inflation Contribution",
    )
    classes = _map()
    shape = VirtualShape("polygon", [(0.5, 0.5), (0.8, 0.5), (0.8, 0.8)], cost=200)
    grids = {m: build_preview_grid(classes, 0.0125, [shape], _params(), mode=m)[0]
             for m in PREVIEW_MODES}
    assert set(np.unique(grids["Occupancy Map"])) <= {0, 254, 255}
    assert set(np.unique(grids["Virtual Layer Only"])) <= {0, 200}
    assert np.any((grids["Static + Inflation"] > 0) & (grids["Static + Inflation"] < 253))
    static_only, _ = build_cost_grid(classes, 0.0125, (), _params(), include_virtual=False)
    assert np.array_equal(grids["Static + Inflation"], static_only)
    assert np.any(grids["Combined Costmap"] == 200)
    contrib = grids["Inflation Contribution"]
    assert np.any((contrib > 0) & (contrib < 253))
    # Inflation contribution có thể chồng lên ô soft-cost 200 nếu inflation từ lethal lan vào;
    # điều quan trọng là nó không tự seed cost mới ngoài base+inflation.
    assert not np.any(contrib > grids["Combined Costmap"])
    assert "Offline Simulation" in OFFLINE_LABEL


def test_render_does_not_accumulate_inflation():
    classes = _map()
    params = _params()
    fresh, _ = build_preview_grid(classes, 0.0125, (), params, mode="Combined Costmap")
    for _ in range(5):
        again, _ = build_preview_grid(classes, 0.0125, (), params, mode="Combined Costmap")
    assert np.array_equal(fresh, again)
    img1 = render_costmap_target(fresh, scale=1)
    img2 = render_costmap_target(again, scale=1)
    assert np.array_equal(img1, img2)


def test_lethal_254_seeds_inflation_but_200_does_not():
    classes = np.full((80, 80), FREE, dtype=np.uint8)
    params = _params()
    soft = VirtualShape("polygon", [(0.1, 0.1), (0.3, 0.1), (0.3, 0.3)], cost=200)
    lethal = VirtualShape("polygon", [(0.1, 0.1), (0.3, 0.1), (0.3, 0.3)], cost=254)
    soft_grid, _ = build_preview_grid(classes, 0.0125, [soft], params, mode="Combined Costmap")
    lethal_grid, _ = build_preview_grid(classes, 0.0125, [lethal], params, mode="Combined Costmap")
    assert np.count_nonzero((soft_grid > 0) & (soft_grid < 253)) < \
           np.count_nonzero((lethal_grid > 0) & (lethal_grid < 253))


def test_stats_cells_and_envelope():
    classes = _map()
    stats = preview_stats(classes, 0.025, _params(), mode="Static + Inflation")
    assert stats["inflation_cells"] == 14
    assert stats["envelope_width_m"] == pytest.approx(0.38 + 0.68)
    assert stats["unknown_cells"] > 0
    assert stats["clearance_after_inflation_m"] >= 0.0


def test_invalid_mode_rejected():
    with pytest.raises(ValueError):
        build_preview_grid(_map(), 0.0125, mode="Nav2 Runtime")


def test_validator_flags_inflation_below_inscribed_and_resolution_mismatch(tmp_path):
    cfg = tmp_path / "nav2_params.yaml"
    cfg.write_text(
        "global_costmap:\n  global_costmap:\n    ros__parameters:\n"
        "      resolution: 0.025\n      footprint: '[[0.19,0.14],[0.19,-0.14],[-0.19,-0.14],[-0.19,0.14]]'\n"
        "      inflation_layer:\n        inflation_radius: 0.10\n        cost_scaling_factor: 10.0\n",
        encoding="utf-8",
    )
    params = CostmapParams(inscribed_radius_m=0.14, inflation_radius_m=0.10,
                           cost_scaling_factor=10.0)
    issues = validate_costmap_config(params, map_resolution=0.0125, path=cfg)
    assert any("inflation" in item and "inscribed" in item for item in issues)
    assert any("resolution" in item for item in issues)
    assert costmap_resolutions(cfg)["global"] == 0.025
