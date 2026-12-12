import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

from mecanum_robot.costmap_autotune import analyze_map, recommend_params

FP = ((0.19, 0.14), (0.19, -0.14), (-0.19, -0.14), (-0.19, 0.14))


def test_make_test_maps_runs(tmp_path):
    out = tmp_path / "maps"
    subprocess.run([sys.executable, "tools/make_test_maps.py", "--out", str(out)], check=True, cwd=Path(__file__).resolve().parents[3])
    assert (out / "M1.yaml").is_file() or (out / "M4.yaml").is_file()


def test_no_hardcoded_map_constants_in_source():
    import re
    root = Path(__file__).resolve().parents[3] / "src" / "mecanum_robot" / "mecanum_robot"
    targets = ["costmap_preview.py", "costmap_autotune.py", "map_cleanup_v2.py", "wall_vectorize.py", "dashboard.py"]
    bad = ["364", "89.4", "89.0", "quan_map"]
    for name in targets:
        p = root / name
        if not p.is_file():
            continue
        text = p.read_text(encoding="utf-8", errors="ignore")
        text = p.read_text(encoding="utf-8", errors="ignore")
        for token in bad:
            # allow in comments? strict: any occurrence counts
            if token in text:
                # exceptions: vector_min_thickness default 0.0125 is px-based legacy; skip known
                if token == "0.0125" and "vector_min_thickness_m" in text:
                    continue
                raise AssertionError(f"{name} contains forbidden token {token}")
