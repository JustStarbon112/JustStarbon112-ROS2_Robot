#!/usr/bin/env python3
"""Convert the centered SolidWorks assembly STL into ROS axes and decimate it.

SolidWorks assembly axes in Complete_centered.SLDASM:
  +Z = physical front, +X = physical left, +Y = physical up.
ROS base_link axes:
  +X = physical front, +Y = physical left, +Z = physical up.

The reference point is the measured centre of the black 260 x 360 x 10 mm
chassis component in the exported assembly, not the bounding box of sensors.
"""

import argparse
from pathlib import Path

import fast_simplification
import numpy as np
import trimesh


CHASSIS_CENTER_MM = np.array([-9.35602188, -10.67504334, 12.18950653])


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("input", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--faces", type=int, default=220_000)
    args = parser.parse_args()

    mesh = trimesh.load_mesh(args.input, process=False)
    mesh.merge_vertices()

    cad = np.asarray(mesh.vertices, dtype=np.float64) - CHASSIS_CENTER_MM
    # (x_ros, y_ros, z_ros) = (z_cad, x_cad, y_cad)
    ros_vertices = np.column_stack((cad[:, 2], cad[:, 0], cad[:, 1]))
    faces = np.asarray(mesh.faces, dtype=np.int32)

    if len(faces) > args.faces:
        ros_vertices, faces = fast_simplification.simplify(
            ros_vertices,
            faces,
            target_count=args.faces,
            agg=5.0,
            preserve_border=True,
        )

    result = trimesh.Trimesh(vertices=ros_vertices, faces=faces, process=False)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    result.export(args.output)
    print(f"faces={len(result.faces)} vertices={len(result.vertices)}")
    print(f"bounds_mm={result.bounds.tolist()}")


if __name__ == "__main__":
    main()
