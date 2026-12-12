import sys
from pathlib import Path

# Cho phép chạy pytest từ source (không cần colcon install): thêm cả hai package vào path.
_SRC = Path(__file__).resolve().parents[2]
for pkg in ("mecanum_ai", "mecanum_robot"):
    p = str(_SRC / pkg)
    if p not in sys.path:
        sys.path.insert(0, p)
