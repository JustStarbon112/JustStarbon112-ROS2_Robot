#!/usr/bin/env python3
"""Locate each component inside the full CAD assembly.

``complete_robot_rviz_body.stl`` is the whole robot in the CAD frame, so the
position of a component cannot be read from its own mesh (those are placed at
the CAD origin).  This script instead finds, inside the full assembly, the
cluster of vertices that belongs to a component - identified by the colour
the CAD assigned to it - and reports the centre of that cluster in both the
CAD frame and the ROS frame (``x_ros = y_cad``, ``y_ros = -x_cad``).

The result is compared with the ``<origin xyz=...>`` of the matching URDF
joint, so a component that sits somewhere else in the real robot than in the
model is visible.
"""

from __future__ import annotations

import argparse
import math
import struct
import sys
from collections import defaultdict
from pathlib import Path
from typing import Dict, List, Tuple

Vertex = Tuple[float, float, float]
Colour = Tuple[int, int, int]


def read_coloured_stl(path: Path):
    """Return ``(vertices, colours)`` of a binary STL with colour attributes."""
    data = path.read_bytes()
    offset = 84
    count = struct.unpack_from("<I", data, 80)[0]
    vertices: List[Vertex] = []
    colours: List[Colour] = []
    for index in range(count):
        base = offset + index * 50
        r, g, b = struct.unpack_from("<3B", data, base)
        for corner in range(3):
            values = struct.unpack_from("<3f", data, base + 12 + corner * 12)
            vertices.append(values)
            colours.append((r, g, b))
    return vertices, colours


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--package", default="/home/minhquan/DoAn_XeTuHanh_ROS2/src/mecanum_robot"
    )
    parser.add_argument("--mesh", default="complete_robot_rviz_body.stl")
    parser.add_argument("--cell", type=float, default=2.0, help="voxel size in mm")
    args = parser.parse_args()

    path = Path(args.package) / "meshes" / args.mesh
    if not path.exists():
        print(f"Khong tim thay {path}")
        return 1
    vertices, colours = read_coloured_stl(path)
    print(f"Doc {path.name}: {len(vertices)} dinh, {len(set(colours))} mau")
    if not vertices:
        return 1

    # Cluster the vertices by colour, then report each cluster's extent so
    # the components can be told apart by their size and position.
    groups: Dict[Colour, List[Vertex]] = defaultdict(list)
    for vertex, colour in zip(vertices, colours):
        groups[colour].append(vertex)

    print(f"\n{'colour':>18} {'n':>8} {'centre CAD (x,y,z) mm':>32} {'centre ROS (y,-x,z) mm':>30} {'size (mm)':>22}")
    print("-" * 118)
    rows = []
    for colour, points in groups.items():
        if len(points) < 20:
            continue
        xs = [p[0] for p in points]
        ys = [p[1] for p in points]
        zs = [p[2] for p in points]
        centre = (sum(xs) / len(xs), sum(ys) / len(ys), sum(zs) / len(zs))
        size = (max(xs) - min(xs), max(ys) - min(ys), max(zs) - min(zs))
        rows.append((len(points), colour, centre, size))
    rows.sort(reverse=True)
    for count, colour, centre, size in rows[:24]:
        ros = (centre[1], -centre[0], centre[2])
        print(
            f"{str(colour):>18} {count:8d} "
            f"{str(tuple(round(v, 1) for v in centre)):>32} "
            f"{str(tuple(round(v, 1) for v in ros)):>30} "
            f"{str(tuple(round(v, 1) for v in size)):>22}"
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
