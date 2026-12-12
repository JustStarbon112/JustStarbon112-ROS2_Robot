#!/usr/bin/env python3
"""So sánh trực quan ⚡ làm sạch map ở 3 bộ tham số — không cần Nav2/RViz.

    python3 tools/nav2_visual_compare.py ~/maps/quan_map_normalized.yaml \
        --out debug_out/nav2_compare

Mỗi bộ ghi:
* ``*_target.png``  — renderer kiểu ảnh mẫu Nav2 (palette đo từ Ảnh 3);
* ``*_exact.png``   — đúng từng ô cost (nearest, không làm mờ dữ liệu);
* ``*_classes.png`` — occupancy đã sạch;
* ``metrics.json``  — số đo trước/sau, p20/p10, guardrail, gai/răng cưa.

Ảnh chỉ để đánh giá; script KHÔNG ghi đè map nguồn.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import cv2
import numpy as np
import yaml

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "src" / "mecanum_robot"))

from mecanum_robot.costmap_preview import (  # noqa: E402
    CostmapParams,
    build_cost_grid,
    load_costmap_params,
    render_cost_grid,
    render_costmap_target,
)
from mecanum_robot.map_cleanup import SLAM_FREE_THRESH, classes_from_gray  # noqa: E402
from mecanum_robot.map_cleanup_v2 import CleanV2Params, clean_nav2_map_v2  # noqa: E402
from mecanum_robot.map_quality import measure_map  # noqa: E402

VARIANTS = {
    "A_default_3px": CleanV2Params(),
    "B_thin_2px": CleanV2Params(vector_max_thickness_m=0.025),
    "C_skeleton_3px": CleanV2Params(vector_method="skeleton"),
}


def load_classes(map_yaml: Path) -> tuple[np.ndarray, float, list[float]]:
    cfg = yaml.safe_load(map_yaml.read_text(encoding="utf-8")) or {}
    image = Path(cfg["image"])
    if not image.is_absolute():
        image = map_yaml.parent / image
    gray = cv2.imread(str(image), cv2.IMREAD_GRAYSCALE)
    if gray is None:
        raise FileNotFoundError(image)
    free_t = min(float(cfg.get("free_thresh", 0.25)), SLAM_FREE_THRESH)
    classes = classes_from_gray(
        gray, free_t, float(cfg.get("occupied_thresh", 0.65)), bool(int(cfg.get("negate", 0)))
    )
    origin = list(cfg.get("origin", [0.0, 0.0, 0.0]))
    return classes, float(cfg["resolution"]), origin


def classes_rgb(classes: np.ndarray) -> np.ndarray:
    image = np.empty((*classes.shape, 3), dtype=np.uint8)
    image[classes == 0] = (232, 232, 232)
    image[classes == 1] = (110, 120, 120)
    image[classes >= 2] = (35, 35, 35)
    return image


def write_rgb(path: Path, rgb: np.ndarray) -> None:
    cv2.imwrite(str(path), cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))


def rounded(metrics: dict) -> dict:
    return {key: (round(value, 4) if isinstance(value, float) else value) for key, value in metrics.items()}


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("map_yaml", type=Path)
    parser.add_argument("--out", type=Path, default=REPO / "debug_out" / "nav2_compare")
    parser.add_argument("--scale", type=int, default=4)
    args = parser.parse_args(argv)

    map_yaml = args.map_yaml.expanduser().resolve()
    out = args.out.expanduser()
    out.mkdir(parents=True, exist_ok=True)
    classes, resolution, origin = load_classes(map_yaml)
    params = load_costmap_params()
    before = measure_map(classes, resolution)
    report: dict = {
        "map": str(map_yaml),
        "resolution": resolution,
        "origin": origin,
        "costmap_params": {
            "inscribed_radius_m": params.inscribed_radius_m,
            "inflation_radius_m": params.inflation_radius_m,
            "cost_scaling_factor": params.cost_scaling_factor,
        },
        "before": rounded(before.as_dict()),
        "variants": {},
    }
    write_rgb(out / "source_target.png", render_costmap_target(
        classes, resolution, (), params, origin=origin, scale=args.scale, grid_m=0.0))
    write_rgb(out / "source_exact.png", render_cost_grid(
        build_cost_grid(classes, resolution, (), params, origin=origin)[0], scale=2))
    write_rgb(out / "source_classes.png", classes_rgb(classes))

    print(f"Map {map_yaml.name}: {classes.shape[1]}×{classes.shape[0]} @ {resolution:g} m/px")
    print(f"Trước: free {before.free_area_m2:.3f} m² · occupied {before.occupied_area_m2:.3f} m² · "
          f"p20 {before.bottleneck_p20_m:.3f} m · roughness {before.roughness:.2f}")
    print(f"{'Bộ':18} {'OK':>3} {'free':>7} {'occ':>7} {'p20':>6} {'p10':>6} {'rough':>6}  ghi chú")
    for name, clean_params in VARIANTS.items():
        result = clean_nav2_map_v2(classes, resolution, clean_params)
        after = measure_map(result.classes, resolution)
        gate = result.report.get("guardrail", {})
        vector = result.report.get("vectorize", {})
        cost, _ = build_cost_grid(result.classes, resolution, (), params, origin=origin)
        write_rgb(out / f"{name}_target.png", render_costmap_target(
            result.classes, resolution, (), params, origin=origin, scale=args.scale, grid_m=0.0))
        write_rgb(out / f"{name}_exact.png", render_cost_grid(cost, scale=2))
        write_rgb(out / f"{name}_classes.png", classes_rgb(result.classes))
        variant = {
            "accepted": result.accepted,
            "reasons": result.reasons,
            "warnings": gate.get("warnings", []),
            "corridor": gate.get("corridor", {}),
            "reach": gate.get("reach"),
            "vectorize": vector,
            "after": rounded(after.as_dict()),
            "params": clean_params.as_dict(),
        }
        report["variants"][name] = variant
        note = "OK" if result.accepted else "BỊ CHẶN"
        if variant["warnings"]:
            note += " · " + "; ".join(variant["warnings"])
        print(f"{name:18} {note:>3} {after.free_area_m2:7.3f} {after.occupied_area_m2:7.3f} "
              f"{after.bottleneck_p20_m:6.3f} {after.bottleneck_p10_m:6.3f} {after.roughness:6.2f}  {note}")

    (out / "metrics.json").write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
    print(f"→ {out / 'metrics.json'}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
