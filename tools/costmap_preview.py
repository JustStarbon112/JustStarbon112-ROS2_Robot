#!/usr/bin/env python3
"""Xem trước costmap kiểu ảnh mẫu Nav2 cho BẤT KỲ bản đồ nào — cùng hàm dựng texture với node costmap_visualizer (ADR-026).

    python3 tools/costmap_preview.py ~/maps/room_map_normalized.yaml [--clean] [--out xem.png] [--scale 4]

Đọc PGM của map → ô vật cản (như static layer của global costmap) → ``render_costmap_texture`` với bán kính inscribed /
inflation lấy từ ``config/nav2_params.yaml``. ``--clean``: làm sạch trước bằng ``map_cleanup.auto_clean`` (như Route Tool).
Không cần mở Nav2 hay RViz. Ảnh ghi theo hướng nhìn từ trên (hàng trên = y lớn).
"""
import argparse
import sys
from pathlib import Path

import cv2
import numpy as np
import yaml

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "src" / "mecanum_robot"))

from mecanum_robot.costmap_texture import render_costmap_texture  # noqa: E402
from mecanum_robot.map_cleanup import OCCUPIED, SLAM_FREE_THRESH, auto_clean, classes_from_gray  # noqa: E402


def nav2_radii(params_path: Path) -> tuple[float, float]:
    params = yaml.safe_load(params_path.read_text())
    glob = params["global_costmap"]["global_costmap"]["ros__parameters"]
    pts = np.abs(np.asarray(yaml.safe_load(glob["footprint"]), dtype=float))
    return float(min(pts[:, 0].max(), pts[:, 1].max())), float(glob["inflation_layer"]["inflation_radius"])


def load_classes(map_yaml: Path):
    cfg = yaml.safe_load(map_yaml.read_text())
    image = Path(cfg["image"])
    gray = cv2.imread(str(image if image.is_absolute() else map_yaml.parent / image), cv2.IMREAD_GRAYSCALE)
    free_t = min(float(cfg.get("free_thresh", 0.25)), SLAM_FREE_THRESH)
    classes = classes_from_gray(gray, free_t, float(cfg.get("occupied_thresh", 0.65)), bool(int(cfg.get("negate", 0))))
    return classes, float(cfg["resolution"]), cfg.get("origin", [0.0, 0.0, 0.0])


def levels_from_classes(classes: np.ndarray) -> np.ndarray:
    """Mức OccupancyGrid theo thứ tự lưới ROS (hàng 0 = y nhỏ): vật cản 100, trống 0, chưa biết −1."""
    lv = np.where(classes == OCCUPIED, 100, np.where(classes == 1, -1, 0)).astype(np.int16)
    return lv[::-1]                                   # PGM hàng 0 = mép TRÊN map


def preview(map_yaml: Path, clean: bool = False, scale: int = 4,
            params: Path = REPO / "src/mecanum_robot/config/nav2_params.yaml") -> np.ndarray:
    classes, res, origin = load_classes(map_yaml)
    if clean:
        classes, _report = auto_clean(classes, res)
    inscribed, inflation = nav2_radii(params)
    rgb = render_costmap_texture(levels_from_classes(classes), res, inscribed, inflation, scale=scale,
                                 origin_xy=(float(origin[0]), float(origin[1])))
    return rgb[::-1]                                  # về hướng nhìn từ trên


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("map_yaml")
    ap.add_argument("--clean", action="store_true")
    ap.add_argument("--scale", type=int, default=4)
    ap.add_argument("--out", default=None)
    a = ap.parse_args(argv)
    map_yaml = Path(a.map_yaml).expanduser()
    rgb = preview(map_yaml, a.clean, a.scale)
    out = Path(a.out) if a.out else map_yaml.with_name(map_yaml.stem + ("_clean" if a.clean else "") + "_costmap.png")
    cv2.imwrite(str(out), cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
    print(f"{map_yaml.name}: {rgb.shape[1]}×{rgb.shape[0]} px → {out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
