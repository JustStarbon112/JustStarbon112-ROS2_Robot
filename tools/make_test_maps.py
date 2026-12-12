#!/usr/bin/env python3
"""Tạo bộ map thử M1..M7 cho costmap autotune (không đụng map thật)."""
import argparse
import shutil
from pathlib import Path

import cv2
import numpy as np
import yaml


def _write(out, name, gray, res, origin=(0.0, 0.0, 0.0)):
    out.mkdir(parents=True, exist_ok=True)
    pgm = out / f"{name}.pgm"
    yml = out / f"{name}.yaml"
    cv2.imwrite(str(pgm), gray)
    yml.write_text(yaml.safe_dump({
        "image": pgm.name,
        "mode": "trinary",
        "resolution": float(res),
        "origin": [float(x) for x in origin],
        "negate": 0,
        "occupied_thresh": 0.65,
        "free_thresh": 0.196,
    }, sort_keys=False, allow_unicode=True), encoding="utf-8")
    return yml


def M1(out, src_pgm, src_yaml):
    shutil.copy2(src_pgm, out / "M1.pgm")
    cfg = yaml.safe_load(Path(src_yaml).read_text())
    cfg["image"] = "M1.pgm"
    (out / "M1.yaml").write_text(yaml.safe_dump(cfg, sort_keys=False, allow_unicode=True), encoding="utf-8")


def _base(h, w, res):
    g = np.full((h, w), 254, dtype=np.uint8)  # unknown? use 205? We'll use 0 free? Simpler: 254 occupied border, 0 free interior
    g[1:-1, 1:-1] = 0
    return g


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="tests/data/maps")
    ap.add_argument("--source-pgm", default="/home/minhquan/maps/quan_map_normalized.pgm.bak")
    ap.add_argument("--source-yaml", default="/home/minhquan/maps/quan_map_normalized.yaml.bak")
    args = ap.parse_args()
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)

    # M1 from backup if available
    if Path(args.source_pgm).is_file():
        M1(out, args.source_pgm, args.source_yaml)
    else:
        g = _base(100, 100, 0.05)
        _write(out, "M1", g, 0.05)

    # M2 rotated M1
    if (out / "M1.pgm").is_file():
        img = cv2.imread(str(out / "M1.pgm"), cv2.IMREAD_GRAYSCALE)
        rot = cv2.rotate(img, cv2.ROTATE_90_CLOCKWISE)
        _write(out, "M2", rot, 0.0125)

    # M3 different resolution
    g = _base(200, 200, 0.025)
    _write(out, "M3", g, 0.025)

    # M4 room 6x8 + column
    g = np.full((160, 120), 254, dtype=np.uint8)
    g[10:150, 10:110] = 0
    cv2.circle(g, (60, 80), 6, 254, -1)
    _write(out, "M4", g, 0.05)

    # M5 corridor thắt 0.45
    g = np.full((120, 120), 254, dtype=np.uint8)
    g[10:110, 10:110] = 0
    g[50:70, 55:65] = 254
    _write(out, "M5", g, 0.05)

    # M6 maze
    g = np.full((120, 120), 254, dtype=np.uint8)
    g[10:110, 10:110] = 0
    for i in range(10, 110, 20):
        g[i:i+2, 10:90] = 254
        g[10:90, i:i+2] = 254
    _write(out, "M6", g, 0.05)

    # M7 = M4 + noise
    if (out / "M4.pgm").is_file():
        img = cv2.imread(str(out / "M4.pgm"), cv2.IMREAD_GRAYSCALE)
        noisy = img.copy()
        rng = np.random.default_rng(0)
        mask = rng.random(img.shape) < 0.01
        noisy[mask] = 254
        _write(out, "M7", noisy, 0.05)

    print(f"created maps in {out}")


if __name__ == "__main__":
    main()
