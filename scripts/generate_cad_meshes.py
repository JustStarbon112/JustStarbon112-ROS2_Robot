#!/usr/bin/env python3
"""Generate RViz meshes from the authoritative mica DXF.

Development-only dependencies: ezdxf, shapely, trimesh and mapbox-earcut.
The chassis is extruded by exactly one CAD unit (1 mm).  Xacro scales that
axis to the configurable ``chassis_thickness``; no physical mica thickness is
inferred here.  Wheel geometry is a visual aid based on the specified 80 mm
diameter and provisional 37 mm width, not geometry extracted from the DXF.
"""

from pathlib import Path
import math

import ezdxf
import numpy as np
from ezdxf.path import make_path
from shapely import set_precision
from shapely.geometry import LineString, Point
from shapely.ops import polygonize, unary_union
import trimesh


ROOT = Path(__file__).resolve().parents[1]
DXF_PATH = ROOT / "src" / "mecanum_robot" / "cad" / "mica2d.DXF"
MESH_DIR = ROOT / "src" / "mecanum_robot" / "meshes"


def chassis_polygon():
    model = ezdxf.readfile(DXF_PATH).modelspace()
    outline_segments = []
    for entity in model:
        if entity.dxftype() not in {"LINE", "ARC"}:
            continue
        points = [(p.x, p.y) for p in make_path(entity).flattening(distance=0.02)]
        outline_segments.append(set_precision(LineString(points), 1e-9))

    outlines = list(polygonize(unary_union(outline_segments)))
    if len(outlines) != 1:
        raise RuntimeError(f"Expected one closed chassis outline, got {len(outlines)}")
    shape = outlines[0]

    # Every CIRCLE in this drawing is a through-hole in the mica plate.
    for circle in model.query("CIRCLE"):
        shape = shape.difference(
            Point(circle.dxf.center.x, circle.dxf.center.y).buffer(
                circle.dxf.radius, quad_segs=32
            )
        )
    if not shape.is_valid:
        raise RuntimeError("DXF contour produced an invalid polygon")
    return shape


def make_chassis() -> trimesh.Trimesh:
    # Input and output mesh coordinates remain millimetres.  Height is 1 mm so
    # the Xacro z scale can equal chassis_thickness in metres.
    mesh = trimesh.creation.extrude_polygon(chassis_polygon(), height=1.0, engine="earcut")
    mesh.remove_unreferenced_vertices()
    return mesh


def align_z_to(vector: np.ndarray) -> np.ndarray:
    return trimesh.geometry.align_vectors(np.array([0.0, 0.0, 1.0]), vector)


def make_mecanum_wheel(handedness: int) -> trimesh.Trimesh:
    """Create one handed visual wheel, centred at the axle and aligned with X."""
    width = 37.0  # provisional visual width supplied by the project owner
    hub = trimesh.creation.cylinder(radius=32.5, height=width, sections=64)
    hub.apply_transform(align_z_to(np.array([1.0, 0.0, 0.0])))
    parts = [hub]

    # Ten distinct diagonal rollers make handedness visible from above.
    for index in range(10):
        angle = 2.0 * math.pi * index / 10.0
        radial = np.array([0.0, math.cos(angle), math.sin(angle)])
        tangent = np.array([0.0, -math.sin(angle), math.cos(angle)])
        direction = (
            np.array([1.0, 0.0, 0.0])
            + float(handedness) * tangent
        ) / math.sqrt(2.0)
        roller = trimesh.creation.capsule(radius=4.2, height=24.0, count=[12, 12])
        roller.apply_transform(align_z_to(direction))
        roller.apply_translation(radial * 35.8)
        parts.append(roller)
    wheel = trimesh.util.concatenate(parts)
    wheel.remove_unreferenced_vertices()
    # Capsule tessellation can protrude slightly at diagonal roller ends.
    # Normalize only the radial YZ plane so the visual diameter remains the
    # specified 80.000 mm while preserving the provisional 37 mm axle width.
    radial_max = np.linalg.norm(wheel.vertices[:, 1:3], axis=1).max()
    wheel.vertices[:, 1:3] *= 40.0 / radial_max
    return wheel


def main() -> None:
    MESH_DIR.mkdir(parents=True, exist_ok=True)
    chassis = make_chassis()
    chassis.export(MESH_DIR / "chassis.stl")
    make_mecanum_wheel(+1).export(MESH_DIR / "mecanum_x_fl_rr.stl")
    make_mecanum_wheel(-1).export(MESH_DIR / "mecanum_x_fr_rl.stl")

    expected = np.array([[-130.0, -180.0, 0.0], [130.0, 180.0, 1.0]])
    if not np.allclose(chassis.bounds, expected, atol=1e-6):
        raise RuntimeError(f"Unexpected chassis bounds: {chassis.bounds}")
    print(f"chassis bounds (mm): {chassis.bounds.tolist()}")
    print(f"chassis watertight: {chassis.is_watertight}")


if __name__ == "__main__":
    main()
