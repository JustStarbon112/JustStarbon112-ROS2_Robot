"""Lưu working map ra bản mới — không bao giờ ghi đè map nguồn."""
from __future__ import annotations

from pathlib import Path
from typing import Any

import cv2
import numpy as np
import yaml
from PyQt5.QtGui import QImage

from ..map_cleanup import classes_from_gray, gray_from_classes


def qimage_to_gray(image: QImage) -> np.ndarray:
    """QImage (có thể RGB32 sau khi edit) → ảnh xám 8-bit, hướng ảnh."""
    if image.isNull():
        raise ValueError("Canvas chưa có bản đồ")
    gray = image.convertToFormat(QImage.Format_Grayscale8)
    width, height = gray.width(), gray.height()
    buffer_ = gray.bits()
    buffer_.setsize(gray.byteCount())
    raw = np.frombuffer(buffer_, dtype=np.uint8).reshape((height, gray.bytesPerLine()))
    return np.ascontiguousarray(raw[:, :width])


def gray_to_qimage(gray: np.ndarray) -> QImage:
    data = np.ascontiguousarray(gray, dtype=np.uint8)
    height, width = data.shape
    return QImage(data.data, width, height, width, QImage.Format_Grayscale8).copy()


def read_map_config(yaml_path: str | Path) -> dict[str, Any]:
    source = Path(yaml_path).expanduser().resolve()
    config = yaml.safe_load(source.read_text(encoding="utf-8")) or {}
    if not isinstance(config, dict) or "image" not in config:
        raise ValueError(f"Không phải occupancy map: {source}")
    config["_source_yaml"] = source
    image = Path(str(config["image"]))
    config["_source_image"] = image if image.is_absolute() else source.parent / image
    return config


def map_thresholds(config: dict[str, Any]) -> tuple[float, float, bool]:
    return (
        float(config.get("free_thresh", 0.196)),
        float(config.get("occupied_thresh", 0.65)),
        bool(config.get("negate", False)),
    )


def classes_from_canvas(view: Any, config: dict[str, Any] | None = None) -> np.ndarray:
    cfg = config or read_map_config(str(view.map_path))
    free_thresh, occupied_thresh, negate = map_thresholds(cfg)
    return classes_from_gray(qimage_to_gray(view.map_image), free_thresh, occupied_thresh, negate)


def unique_path(directory: Path, stem: str, suffix: str) -> Path:
    """Trả đường dẫn chưa tồn tại; không bao giờ ghi đè."""
    directory.mkdir(parents=True, exist_ok=True)
    candidate = directory / f"{stem}{suffix}"
    counter = 1
    while candidate.exists():
        candidate = directory / f"{stem}_{counter}{suffix}"
        counter += 1
    return candidate


def save_map_copy(view: Any, directory: str | Path, stem: str) -> dict[str, Path]:
    """Ghi canvas hiện tại thành cặp YAML/PGM mới."""
    config = read_map_config(str(view.map_path))
    gray = qimage_to_gray(view.map_image)
    free_thresh, occupied_thresh, negate = map_thresholds(config)
    classes = classes_from_gray(gray, free_thresh, occupied_thresh, negate)
    canonical = gray_from_classes(classes, free_thresh, occupied_thresh, negate)

    yaml_path = unique_path(Path(directory).expanduser(), stem, ".yaml")
    image_path = yaml_path.with_suffix(".pgm")
    if not cv2.imwrite(str(image_path), canonical):
        raise OSError(f"Không ghi được ảnh map: {image_path}")

    output = {k: v for k, v in config.items() if not k.startswith("_")}
    output["image"] = image_path.name
    output["resolution"] = float(getattr(view, "resolution", 0.0) or config.get("resolution", 0.05))
    origin = getattr(view, "origin", None) or config.get("origin", [0.0, 0.0, 0.0])
    output["origin"] = [float(v) for v in origin]
    output["free_thresh"] = free_thresh
    output["occupied_thresh"] = occupied_thresh
    output["negate"] = negate
    yaml_path.write_text(
        yaml.safe_dump(output, allow_unicode=True, sort_keys=False), encoding="utf-8"
    )
    return {"yaml": yaml_path, "image": image_path, "classes": classes}
