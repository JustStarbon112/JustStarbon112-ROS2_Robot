#!/usr/bin/env python3
"""Split the four exact Mecanum wheel instances out of the centered CAD mesh.

SolidWorks' component STL exports are global-coordinate meshes. Their triangles
also occur in complete_robot.STL, so remove those exact faces from the static
assembly before converting/decimating its body. Per-wheel outputs are translated
to each URDF joint origin and remain in millimetres (URDF scales by 0.001).
"""

from __future__ import annotations

import argparse
from pathlib import Path

import fast_simplification
import numpy as np
import trimesh


CHASSIS_CENTER_MM = np.array([-9.35602188, -10.67504334, 12.18950653])
# name, source component, ROS joint origin in mm (x=front, y=left, z=wheel axle)
WHEELS = (
    ("front_left", "probe - MecanumWheel80_imported-7.STL", (119.000, 104.7785, -25.0)),
    ("front_right", "probe - MecanumWheel80_imported-8.STL", (119.000, -104.7785, -25.0)),
    ("rear_left", "probe - MecanumWheel80_imported-4.STL", (-118.958, 104.7785, -25.0)),
    ("rear_right", "probe - MecanumWheel80_imported-2.STL", (-118.958, -104.7785, -25.0)),
)


def ros_axes(vertices: np.ndarray) -> np.ndarray:
    centered = vertices.astype(np.float64) - CHASSIS_CENTER_MM
    # CAD: +Z front, +X left, +Y up. ROS: +X front, +Y left, +Z up.
    return centered[:, (2, 0, 1)]


def triangle_keys(vertices: np.ndarray, faces: np.ndarray) -> np.ndarray:
    triangles = np.sort(np.round(vertices[faces], 3).astype(np.int64), axis=1)
    return triangles.reshape((-1, 9))


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("assembly", type=Path, help="high-resolution complete_robot.STL")
    parser.add_argument("wheel_directory", type=Path, help="directory with four exported wheel STLs")
    parser.add_argument("output_directory", type=Path)
    parser.add_argument("--body-faces", type=int, default=220_000)
    args = parser.parse_args()

    assembly = trimesh.load_mesh(args.assembly, process=False)
    assembly_faces = np.asarray(assembly.faces, dtype=np.int32)
    static_keys = triangle_keys(assembly.vertices, assembly_faces)
    removed = np.zeros(len(assembly_faces), dtype=bool)

    args.output_directory.mkdir(parents=True, exist_ok=True)
    for name, filename, joint_origin in WHEELS:
        source = trimesh.load_mesh(args.wheel_directory / filename, process=False)
        source_faces = np.asarray(source.faces, dtype=np.int32)
        keys = triangle_keys(source.vertices, source_faces)
        # Exact CAD component export is present in the assembly at 0.001 mm
        # triangle quantization. Matching the whole triangle prevents spatial
        # cropping from cutting nearby chassis/motor-mount geometry.
        lookup = {tuple(row) for row in static_keys}
        present = np.array([tuple(row) in lookup for row in keys], dtype=bool)
        if present.sum() != len(source_faces):
            raise RuntimeError(f"{filename}: only {present.sum()}/{len(source_faces)} triangles matched assembly")
        source_key_set = {tuple(row) for row in keys}
        selected = np.fromiter((tuple(row) in source_key_set for row in static_keys), dtype=bool, count=len(static_keys))
        if selected.sum() < len(source_faces):
            raise RuntimeError(f"{filename}: matched only {selected.sum()} assembly triangles, expected at least {len(source_faces)}")
        removed |= selected

        local_ros = ros_axes(source.vertices) - np.asarray(joint_origin, dtype=np.float64)
        wheel = trimesh.Trimesh(vertices=local_ros, faces=source_faces, process=False)
        wheel.export(args.output_directory / f"{name}_wheel_cad.stl")
        print(f"{name}: {len(source_faces)} CAD triangles extracted")

    body_faces = assembly_faces[~removed]
    body_vertices = ros_axes(assembly.vertices)
    body = trimesh.Trimesh(vertices=body_vertices, faces=body_faces, process=False)
    body.merge_vertices()
    body.remove_unreferenced_vertices()
    if len(body.faces) > args.body_faces:
        simplified_vertices, simplified_faces = fast_simplification.simplify(
            np.asarray(body.vertices), np.asarray(body.faces, dtype=np.int32),
            target_count=args.body_faces, agg=5.0, preserve_border=True,
        )
        body = trimesh.Trimesh(vertices=simplified_vertices, faces=simplified_faces, process=False)
    body.export(args.output_directory / "complete_robot_rviz_body.stl")
    print(f"body: {len(body.faces)} triangles; bounds_mm={body.bounds.tolist()}")


if __name__ == "__main__":
    main()
