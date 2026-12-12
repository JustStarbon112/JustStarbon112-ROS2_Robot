#!/usr/bin/env python3
"""Dời khối camera trong mesh CAD RViz cho khớp vị trí thật (ADR-018).

Mesh `complete_robot_rviz_body.stl` (mm, khung base_link) chứa khối camera ở x 152–180, z 134–164 mm.
Số đo robot thật 2026-11-15: mặt trước ống kính x = 185.6 mm (LiDAR ∅55.6 tâm 102.8 → mép trước 130.6 + 55),
tâm ống kính z = 140 mm (205 mm từ sàn − 65 mm base_link). Chỉ dời các tam giác có MỌI đỉnh trong hộp camera.

    python3 scripts/shift_cad_camera.py            # in thông tin, không ghi
    python3 scripts/shift_cad_camera.py --write    # ghi; bản gốc nằm trong git (git show HEAD~:<mesh>)
"""
import argparse
import struct
import sys
from pathlib import Path

import numpy as np

MESH = Path(__file__).resolve().parents[1] / "src/mecanum_robot/meshes/complete_robot_rviz_body.stl"
DT = np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
# Hộp chọn khối camera (mm, khung base_link) — từ phân tích mesh 2026-11-15.
X_MIN, Y_MIN, Y_MAX, Z_MIN = 150.0, -50.0, 58.0, 134.5
LENS_FRONT_CAD, LENS_FRONT_REAL = 180.0, 185.6
LENS_Z_CAD, LENS_Z_REAL = 150.5, 140.0   # tâm khối camera CAD (bbox 137–164 mm)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--write", action="store_true")
    a = ap.parse_args(argv)
    src = MESH
    raw = src.read_bytes()
    n = struct.unpack("<I", raw[80:84])[0]
    if 84 + 50 * n != len(raw):
        raise SystemExit("STL không phải nhị phân")
    tris = np.frombuffer(raw[84:], dtype=DT, count=n).copy()
    v = tris["v"]
    sel = ((v[:, :, 0] >= X_MIN).all(1) & (v[:, :, 1] >= Y_MIN).all(1)
           & (v[:, :, 1] <= Y_MAX).all(1) & (v[:, :, 2] >= Z_MIN).all(1))
    d = np.array([LENS_FRONT_REAL - LENS_FRONT_CAD, 0.0, LENS_Z_REAL - LENS_Z_CAD], dtype=np.float32)
    box = v[sel].reshape(-1, 3)
    print(f"Nguồn {src.name}: {n} tam giác; chọn {int(sel.sum())} tam giác camera, "
          f"bbox {box.min(0).round(1)} → {box.max(0).round(1)} mm; dời {d} mm")
    if sel.sum() == 0 or abs(float(box[:, 0].max()) - LENS_FRONT_CAD) > 0.5:
        print("Mesh không còn ở vị trí CAD gốc (đã dời rồi?) — không làm gì.")
        return 1
    if not a.write:
        return 0
    tris["v"][sel] = v[sel] + d
    MESH.write_bytes(raw[:84] + tris.tobytes())
    print(f"Đã ghi {MESH}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
