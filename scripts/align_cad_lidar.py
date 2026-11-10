#!/usr/bin/env python3
"""Separate and level the C1M1 component embedded in the centered CAD mesh.

The mesh is already converted to ROS axes by split_complete_robot_wheels.py.
This script finds the unique C1-sized connected component at the top/front,
removes it from the static body STL, levels its shortest PCA axis to +Z around
its existing center, and exports it as an independent visual mesh.
"""

from pathlib import Path

import numpy as np
import trimesh


ROOT = Path(__file__).resolve().parents[1]
MESHES = ROOT / "src/mecanum_robot/meshes"
BODY = MESHES / "complete_robot_rviz_body.stl"
LIDAR = MESHES / "rplidar_c1_upright.stl"


def main() -> None:
    mesh = trimesh.load_mesh(BODY, process=True)
    components = trimesh.graph.connected_components(
        mesh.face_adjacency,
        nodes=np.arange(len(mesh.faces), dtype=np.int64),
        engine="scipy",
    )
    candidates = []
    for faces in components:
        if len(faces) < 2500:
            continue
        points = mesh.vertices[np.unique(mesh.faces[faces])]
        bounds = np.vstack((points.min(axis=0), points.max(axis=0)))
        extent = bounds[1] - bounds[0]
        center = bounds.mean(axis=0)
        # C1M1 CAD part bounds in this assembly: front (+X), near centerline,
        # high on chassis. These checks prevent accidentally selecting a motor.
        if (55.0 < extent[0] < 75.0 and 50.0 < extent[1] < 65.0
                and 35.0 < extent[2] < 50.0
                and 30.0 < center[0] < 80.0
                and -20.0 < center[1] < 20.0
                and 140.0 < center[2] < 180.0):
            candidates.append((faces, points, bounds))

    if len(candidates) != 1:
        raise RuntimeError(f"Expected exactly one C1M1 mesh component; found {len(candidates)}")

    lidar_faces, points, bounds = candidates[0]
    center = bounds.mean(axis=0)
    covariance = np.cov(points.T)
    eigenvalues, eigenvectors = np.linalg.eigh(covariance)
    up = eigenvectors[:, np.argmin(eigenvalues)]
    if up[2] < 0.0:
        up = -up
    cross = np.cross(up, np.array([0.0, 0.0, 1.0]))
    sine = float(np.linalg.norm(cross))
    cosine = float(np.clip(np.dot(up, [0.0, 0.0, 1.0]), -1.0, 1.0))
    if sine < 1e-10:
        rotation = np.eye(3)
        angle = 0.0
    else:
        rotation4 = trimesh.transformations.rotation_matrix(
            np.arctan2(sine, cosine), cross / sine
        )
        rotation = rotation4[:3, :3]
        angle = float(np.degrees(np.arctan2(sine, cosine)))

    lidar_vertices = mesh.vertices.copy()
    local = lidar_vertices[np.unique(mesh.faces[lidar_faces])] - center
    aligned = local @ rotation.T
    selected_vertices = np.unique(mesh.faces[lidar_faces])
    vertex_map = np.full(len(mesh.vertices), -1, dtype=np.int64)
    vertex_map[selected_vertices] = np.arange(len(selected_vertices))
    lidar_mesh = trimesh.Trimesh(
        vertices=aligned,
        faces=vertex_map[mesh.faces[lidar_faces]],
        process=False,
    )

    body_keep = np.ones(len(mesh.faces), dtype=bool)
    body_keep[lidar_faces] = False
    body_mesh = trimesh.Trimesh(
        vertices=mesh.vertices,
        faces=mesh.faces[body_keep],
        process=False,
    )
    body_mesh.remove_unreferenced_vertices()
    lidar_mesh.export(LIDAR)
    body_mesh.export(BODY)

    print(f"LiDAR center xyz (m): {(center / 1000.0).tolist()}")
    print(f"Level correction: {angle:.4f} degrees")
    print(f"Extracted {len(lidar_faces)} triangles; body now {len(body_mesh.faces)} triangles")


if __name__ == "__main__":
    main()
