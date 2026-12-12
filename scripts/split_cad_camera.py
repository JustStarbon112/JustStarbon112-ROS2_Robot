#!/usr/bin/env python3
"""Tách khối camera khỏi mesh thân CAD thành mesh riêng gắn vào `camera_link` (ADR-019).

Trước: 300 tam giác camera nằm trong `complete_robot_rviz_body.stl` (màu xám thân robot), đã được
`shift_cad_camera.py` dời về vị trí đo thật (ADR-018). Sau:
- `meshes/camera_cad.stl`: khối camera trong khung `camera_link` (mm, nhân nghịch đảo pose mặc định) để URDF
  tô đen và gắn vào frame camera;
- `complete_robot_rviz_body.stl`: thân robot KHÔNG còn khối camera.

Tam giác camera được nhận diện bằng cách so với mesh gốc trong git (`git show <rev>:<mesh>`): tam giác nào
khác gốc chính là 300 tam giác đã dời. Chạy lại khi đã tách sẽ báo và không làm gì.

    python3 scripts/split_cad_camera.py --git-rev HEAD           # in thông tin
    python3 scripts/split_cad_camera.py --git-rev HEAD --write
"""
import argparse
import math
import subprocess
import sys
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[1]
REL = "src/mecanum_robot/meshes/complete_robot_rviz_body.stl"
BODY = REPO / REL
CAMERA = REPO / "src/mecanum_robot/meshes/camera_cad.stl"
DT = np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
# Pose mặc định camera_link trong base_link (ADR-018/019) — phải trùng mặc định trong URDF.
CAM_XYZ_MM = np.array([176.6, 0.0, 140.0])  # mesh đã lùi thêm 5 mm sau khi tách (mặt kính x 180.6, đo 2026-11-15)
CAM_YAW = 0.0  # ADR-022: camera_link theo thân robot (trước: 0.14415)


def read_stl(raw: bytes):
    n = int(np.frombuffer(raw[80:84], "<u4")[0])
    if 84 + 50 * n != len(raw):
        raise SystemExit("STL không phải nhị phân")
    return raw[:80], np.frombuffer(raw[84:], dtype=DT, count=n).copy()


def write_stl(path: Path, header: bytes, tris) -> None:
    path.write_bytes(header + np.uint32(len(tris)).tobytes() + tris.tobytes())


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--git-rev", default="HEAD", help="revision chứa mesh CAD gốc (trước ADR-018)")
    ap.add_argument("--write", action="store_true")
    a = ap.parse_args(argv)
    header, cur = read_stl(BODY.read_bytes())
    _, orig = read_stl(subprocess.run(["git", "show", f"{a.git_rev}:{REL}"], cwd=REPO, capture_output=True,
                                      check=True).stdout)
    if len(cur) != len(orig):
        print(f"Body mesh có {len(cur)} tam giác, gốc {len(orig)} — đã tách rồi? Không làm gì.")
        return 1
    moved = np.abs(cur["v"] - orig["v"]).max(axis=(1, 2)) > 1e-3
    cam = cur[moved].copy()
    if not 50 <= moved.sum() <= 1000:
        print(f"Số tam giác khác gốc = {int(moved.sum())} — không giống khối camera. Dừng.")
        return 2
    pts = cam["v"].reshape(-1, 3)
    print(f"Khối camera: {int(moved.sum())} tam giác, bbox {pts.min(0).round(1)} → {pts.max(0).round(1)} mm (base_link)")
    # base_link → camera_link: p_cam = Rz(-yaw) · (p - t)
    c, s = math.cos(-CAM_YAW), math.sin(-CAM_YAW)
    R = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]], dtype=np.float64)
    local = (R @ (pts.astype(np.float64) - CAM_XYZ_MM).T).T
    cam["v"] = local.reshape(-1, 3, 3).astype(np.float32)
    nrm = np.cross(cam["v"][:, 1] - cam["v"][:, 0], cam["v"][:, 2] - cam["v"][:, 0])
    cam["n"] = (nrm / np.maximum(np.linalg.norm(nrm, axis=1, keepdims=True), 1e-9)).astype(np.float32)
    print(f"Trong camera_link: bbox {local.min(0).round(1)} → {local.max(0).round(1)} mm")
    if not a.write:
        return 0
    write_stl(CAMERA, b"camera_cad: camera block in camera_link frame (mm), ADR-019".ljust(80, b" "), cam)
    write_stl(BODY, header, cur[~moved])
    print(f"Đã ghi {CAMERA.name} ({len(cam)} tam giác) và {BODY.name} ({int((~moved).sum())} tam giác)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
