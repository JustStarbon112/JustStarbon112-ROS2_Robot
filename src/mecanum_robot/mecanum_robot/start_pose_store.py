"""Vị trí ban đầu theo từng bản đồ (ADR-042): lần cuối người dùng đặt robot bằng 2D Pose Estimate (hoặc pose cấu hình).

Lưu ở ``~/.config/mecanum_robot/start_poses.json`` (ngoài repo, như các hiệu chuẩn khác):
``{"<tên map>": {"x": .., "y": .., "yaw": .., "time": epoch, "source": "2D Pose Estimate"}}``.
Dashboard dùng lại khi bật AMCL cho map đó; trợ lý AI đọc để nói "vị trí ban đầu".
"""
from __future__ import annotations

import json
import math
import os
import time
from pathlib import Path


def store_path() -> Path:
    return Path(os.environ.get("MECANUM_START_POSE_FILE", "~/.config/mecanum_robot/start_poses.json")).expanduser()


def map_key(map_path_or_name: str | None) -> str:
    """Tên map không đuôi, bỏ hậu tố _normalized (cùng một map dù nạp bản chuẩn hoá)."""
    stem = Path(str(map_path_or_name or "")).name
    for suffix in (".yaml", ".yml"):
        if stem.endswith(suffix):
            stem = stem[: -len(suffix)]
    return stem[: -len("_normalized")] if stem.endswith("_normalized") else stem


def load_all(path: Path | None = None) -> dict:
    try:
        data = json.loads((path or store_path()).read_text(encoding="utf-8"))
        return data if isinstance(data, dict) else {}
    except (OSError, ValueError):
        return {}


def load(map_name: str | None, path: Path | None = None) -> dict | None:
    item = load_all(path).get(map_key(map_name))
    try:
        if item and all(math.isfinite(float(item[k])) for k in ("x", "y", "yaw")):
            return item
    except (KeyError, TypeError, ValueError):
        pass
    return None


def save(map_name: str | None, x: float, y: float, yaw: float, source: str = "2D Pose Estimate",
         path: Path | None = None) -> bool:
    key = map_key(map_name)
    if not key or not all(math.isfinite(v) for v in (x, y, yaw)):
        return False
    p = path or store_path()
    data = load_all(p)
    data[key] = {"x": round(float(x), 3), "y": round(float(y), 3), "yaw": round(float(yaw), 4),
                 "time": round(time.time(), 1), "source": source}
    try:
        p.parent.mkdir(parents=True, exist_ok=True)
        tmp = p.with_suffix(".tmp")
        tmp.write_text(json.dumps(data, ensure_ascii=False, indent=1), encoding="utf-8")
        tmp.replace(p)
        return True
    except OSError:
        return False
