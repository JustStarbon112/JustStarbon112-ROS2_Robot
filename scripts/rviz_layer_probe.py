#!/usr/bin/env python3
"""Generate isolated RViz configs for SAS static-costmap layer audits.

Profiles (matching docs/reports/SAS_STATIC_COSTMAP_RVIZ_FIX.md):
  static   - map + global static/inflation mesh
  global   - map + global mesh
  local    - map + local rolling-window mesh
  lidar    - map + /scan/visual
  camera   - map + /map_3d/visual_mesh
  nav2     - production view; dynamic/camera overlays off
  combined - every layer, including valid dynamic obstacles

Usage:
  source /opt/ros/humble/setup.bash
  source install/setup.bash
  python3 scripts/rviz_layer_probe.py --out-dir /tmp/rviz_profiles
  rviz2 -d /tmp/rviz_profiles/mecanum_static.rviz

The script only rewrites Enabled/Value flags in copies. It never edits the
source config, map PGM/YAML, or Nav2 parameters.
"""

from __future__ import annotations

import argparse
import copy
import sys
from pathlib import Path

import yaml

from mecanum_robot.rviz_mode_manager import LAYER_PROFILES, apply_layer_profile

DEFAULT_BASE = Path(__file__).resolve().parents[1] / "src/mecanum_robot/rviz/mecanum_mapping.rviz"


def generate(base: Path, out_dir: Path, profiles: list[str]) -> list[Path]:
    config = yaml.safe_load(base.read_text(encoding="utf-8")) or {}
    visualization = config.get("Visualization Manager") or {}
    if not visualization.get("Displays"):
        raise RuntimeError(f"{base}: không có Visualization Manager/Displays")
    out_dir.mkdir(parents=True, exist_ok=True)
    written: list[Path] = []
    for profile in profiles:
        item = copy.deepcopy(config)
        vm = item.setdefault("Visualization Manager", {})
        apply_layer_profile(vm, profile)
        target = out_dir / f"mecanum_{profile}.rviz"
        target.write_text(yaml.safe_dump(item, sort_keys=False, allow_unicode=True),
                          encoding="utf-8")
        written.append(target)
    return written


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--base", type=Path, default=DEFAULT_BASE)
    parser.add_argument("--out-dir", type=Path, default=Path("/tmp/mecanum_rviz_profiles"))
    parser.add_argument("--profiles", nargs="+", choices=LAYER_PROFILES,
                        default=list(LAYER_PROFILES))
    args = parser.parse_args()
    if not args.base.is_file():
        print(f"Không thấy config gốc: {args.base}", file=sys.stderr)
        return 2
    for path in generate(args.base, args.out_dir, args.profiles):
        print(path)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
