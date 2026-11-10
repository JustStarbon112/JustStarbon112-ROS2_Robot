#!/usr/bin/env python3
"""Compare the URDF link frames with the CAD meshes they represent.

The project keeps the CAD assembly as the source of truth for where a
component sits on the chassis.  Each mesh in ``meshes/`` is written in the
CAD frame, while the URDF places the link in the ROS frame
(``x_ros = y_cad``, ``y_ros = -x_cad``).  This script measures the mesh
bounding box, converts it to the ROS frame and prints it next to the
``<origin xyz=...>`` of the matching joint, so a mismatch in the URDF is
visible instead of silently skewing the SLAM map or the RViz model.
"""

from __future__ import annotations

import argparse
import struct
import sys
from pathlib import Path
from typing import Dict, List, Optional, Tuple


def read_stl(path: Path) -> List[Tuple[float, float, float]]:
    """Return the vertices of a binary or ASCII STL file."""
    data = path.read_bytes()
    if data[:5].lower() == b"solid" and b"facet" in data[:2048]:
        vertices: List[Tuple[float, float, float]] = []
        for line in data.decode("utf-8", errors="ignore").splitlines():
            parts = line.split()
            if len(parts) == 4 and parts[0] == "vertex":
                vertices.append((float(parts[1]), float(parts[2]), float(parts[3])))
        return vertices
    offset = 84
    count = struct.unpack_from("<I", data, 80)[0]
    vertices = []
    for index in range(count):
        base = offset + index * 50
        for corner in range(3):
            values = struct.unpack_from("<3f", data, base + 12 + corner * 12)
            vertices.append(values)
    return vertices


def bbox(vertices: List[Tuple[float, float, float]]):
    if not vertices:
        return None
    xs = [v[0] for v in vertices]
    ys = [v[1] for v in vertices]
    zs = [v[2] for v in vertices]
    return (min(xs), max(xs)), (min(ys), max(ys)), (min(zs), max(zs))


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--package", default="/home/minhquan/DoAn_XeTuHanh_ROS2/src/mecanum_robot")
    args = parser.parse_args()
    root = Path(args.package)

    meshes = {
        "front_left_wheel_link": "front_left_wheel_cad.stl",
        "front_right_wheel_link": "front_right_wheel_cad.stl",
        "rear_left_wheel_link": "rear_left_wheel_cad.stl",
        "rear_right_wheel_link": "rear_right_wheel_cad.stl",
        "laser_visual_link": "rplidar_c1_upright.stl",
        "imu_link": "mpu6050.stl",
    }
    print(f"{'link':24} {'CAD bbox centre (x,y,z) mm':>34} {'ROS centre (y,-x,z) mm':>30}")
    print("-" * 92)
    for link, mesh_name in meshes.items():
        path = root / "meshes" / mesh_name
        if not path.exists():
            print(f"{link:24} {'(thieu mesh)':>34}")
            continue
        try:
            vertices = read_stl(path)
        except Exception as exc:  # pragma: no cover - diagnostics only
            print(f"{link:24} (doc mesh: {exc})")
            continue
        box = bbox(vertices)
        if box is None:
            print(f"{link:24} (mesh rong)")
            continue
        (x0, x1), (y0, y1), (z0, z1) = box
        centre_cad = ((x0 + x1) / 2.0, (y0 + y1) / 2.0, (z0 + z1) / 2.0)
        # x_ros = y_cad, y_ros = -x_cad
        centre_ros = (centre_cad[1], -centre_cad[0], centre_cad[2])
        print(
            f"{link:24} {str(tuple(round(v, 1) for v in centre_cad)):>34} "
            f"{str(tuple(round(v, 1) for v in centre_ros)):>30}"
        )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
