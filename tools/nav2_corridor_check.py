#!/usr/bin/env python3
"""Khe nào trên map robot đi qua được với cấu hình Nav2 hiện tại (so với cấu hình trước ADR-025).

    python3 tools/nav2_corridor_check.py ~/maps/3t_map_normalized.yaml [--out khe.png] [--max-width 0.9]

In bảng các khe hẹp (bề rộng cm, planner/MPPI đi được không) và ghi ảnh đánh dấu: xanh = cả hai cấu hình qua,
cam = chỉ cấu hình mới qua, đỏ = không qua.
"""
import argparse
import sys
from pathlib import Path

import cv2
import yaml

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "src" / "mecanum_robot"))

from mecanum_robot.corridor_check import (RobotClearance, bottlenecks, footprint_clearance, render,  # noqa: E402
                                          verdict)
from mecanum_robot.map_cleanup import SLAM_FREE_THRESH, classes_from_gray  # noqa: E402


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("map_yaml")
    ap.add_argument("--params", default=str(REPO / "src/mecanum_robot/config/nav2_params.yaml"))
    ap.add_argument("--out", default=None, help="ảnh PNG đánh dấu khe (mặc định <map>_corridors.png cạnh map)")
    ap.add_argument("--max-width", type=float, default=0.9, help="chỉ báo khe hẹp hơn (m)")
    a = ap.parse_args(argv)

    map_yaml = Path(a.map_yaml).expanduser()
    cfg = yaml.safe_load(map_yaml.read_text())
    image = Path(cfg["image"])
    gray = cv2.imread(str(image if image.is_absolute() else map_yaml.parent / image), cv2.IMREAD_GRAYSCALE)
    free_t = min(float(cfg.get("free_thresh", 0.25)), SLAM_FREE_THRESH)
    classes = classes_from_gray(gray, free_t, float(cfg.get("occupied_thresh", 0.65)), bool(int(cfg.get("negate", 0))))
    res = float(cfg["resolution"])

    params = yaml.safe_load(Path(a.params).read_text())
    local = params["local_costmap"]["local_costmap"]["ros__parameters"]
    critic = params["controller_server"]["ros__parameters"]["FollowPath"]["ObstaclesCritic"]
    robots = {
        "trước ADR-025": RobotClearance(inscribed_m=0.15, half_width_m=0.15, margin_m=0.08),
        "hiện tại": footprint_clearance(yaml.safe_load(local["footprint"]), float(critic["collision_margin_distance"])),
    }
    found = bottlenecks(classes, res, a.max_width)
    print(f"Map {map_yaml.name}: {classes.shape[1]}×{classes.shape[0]} ô @ {res} m — {len(found)} khe < {a.max_width} m")
    for name, robot in robots.items():
        print(f"  {name}: planner cần khe > {2 * robot.inscribed_m * 100:.0f} cm, MPPI cần ≥ {2 * robot.mppi_need_m * 100:.0f} cm")
    print(f"{'#':>3} {'X (m)':>7} {'Y (m)':>7} {'rộng':>6}  " + "  ".join(f"{n:>18}" for n in robots))
    origin = cfg.get("origin", [0, 0, 0])
    for i, (r, c, w) in enumerate(found, 1):
        # hàng 0 của ảnh PGM là mép TRÊN map (y lớn nhất)
        x, y = origin[0] + (c + 0.5) * res, origin[1] + (classes.shape[0] - r - 0.5) * res
        cells = []
        for robot in robots.values():
            plan_ok, mppi_ok = verdict(w, robot)
            cells.append(("planner ✓" if plan_ok else "planner ✗") + (" MPPI ✓" if mppi_ok else " MPPI ✗"))
        print(f"{i:>3} {x:7.2f} {y:7.2f} {w * 100:5.0f}cm  " + "  ".join(f"{t:>18}" for t in cells))
    out = Path(a.out) if a.out else map_yaml.with_name(map_yaml.stem + "_corridors.png")
    cv2.imwrite(str(out), render(classes, res, found, robots))
    print(f"Ảnh: {out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
