"""Create a higher-resolution, contour-smoothed occupancy map for Nav2.

The original SLAM map is kept intact.  The normalized map preserves the same
world origin and physical extent while supersampling occupied contours so
map_server, AMCL, Nav2, RViz, and the dashboard all consume one consistent map.
"""

from __future__ import annotations

import os
import tempfile
from pathlib import Path
from typing import Any

import cv2
import numpy as np
import yaml


NORMALIZATION_SCALE = 4
MAX_NORMALIZED_PIXELS = 20_000_000


def _atomic_write_image(path: Path, image: np.ndarray) -> None:
    fd, temporary = tempfile.mkstemp(prefix=f".{path.stem}_", suffix=path.suffix, dir=path.parent)
    os.close(fd)
    try:
        if not cv2.imwrite(temporary, image):
            raise OSError(f"Không ghi được ảnh map: {path}")
        os.replace(temporary, path)
    finally:
        if os.path.exists(temporary):
            os.unlink(temporary)


def _atomic_write_yaml(path: Path, config: dict[str, Any]) -> None:
    fd, temporary = tempfile.mkstemp(prefix=f".{path.stem}_", suffix=path.suffix, dir=path.parent)
    os.close(fd)
    try:
        Path(temporary).write_text(
            yaml.safe_dump(config, sort_keys=False, allow_unicode=True), encoding="utf-8"
        )
        os.replace(temporary, path)
    finally:
        if os.path.exists(temporary):
            os.unlink(temporary)


def normalize_saved_map(yaml_path: str | Path) -> Path:
    """Write and return a smoothed sibling map without modifying the SLAM map.

    Occupied contours are vector-simplified by less than half an input cell,
    then rasterized at higher resolution. Unknown cells remain unknown and the
    physical map bounds/origin are unchanged. This improves edge appearance
    without converting walls to zero-width lines that a planner could cross.
    """
    source_yaml = Path(yaml_path).expanduser().resolve()
    config = yaml.safe_load(source_yaml.read_text(encoding="utf-8")) or {}
    source_image = Path(str(config["image"]))
    if not source_image.is_absolute():
        source_image = source_yaml.parent / source_image
    grayscale = cv2.imread(str(source_image), cv2.IMREAD_GRAYSCALE)
    if grayscale is None or grayscale.size == 0:
        raise ValueError(f"Không đọc được ảnh occupancy: {source_image}")

    width, height = grayscale.shape[1], grayscale.shape[0]
    scale = 1 if config.get("mecanum_normalization") else NORMALIZATION_SCALE
    if width * height * scale * scale > MAX_NORMALIZED_PIXELS:
        scale = max(1, int((MAX_NORMALIZED_PIXELS / (width * height)) ** 0.5))

    free_threshold = float(config.get("free_thresh", 0.25))
    occupied_threshold = float(config.get("occupied_thresh", 0.65))
    negate = bool(int(config.get("negate", 0)))
    probability = grayscale.astype(np.float32) / 255.0
    if not negate:
        probability = 1.0 - probability
    classes = np.ones(grayscale.shape, dtype=np.uint8)  # 0 free, 1 unknown, 2 occupied
    classes[probability <= free_threshold] = 0
    classes[probability >= occupied_threshold] = 2

    occupied = (classes == 2).astype(np.uint8) * 255
    contour_result = cv2.findContours(occupied, cv2.RETR_TREE, cv2.CHAIN_APPROX_SIMPLE)
    contours, hierarchy = contour_result[-2], contour_result[-1]
    if scale > 1:
        output_size = (width * scale, height * scale)
        normalized_classes = cv2.resize(classes, output_size, interpolation=cv2.INTER_NEAREST)
        normalized_occupied = np.zeros((height * scale, width * scale), dtype=np.uint8)
        if hierarchy is not None:
            for index, contour in enumerate(contours):
                depth, parent = 0, int(hierarchy[0][index][3])
                while parent >= 0:
                    depth += 1
                    parent = int(hierarchy[0][parent][3])
                epsilon = max(0.1, scale * 0.30)
                polygon = cv2.approxPolyDP(contour, epsilon, True).astype(np.float32) * scale
                polygon = np.rint(polygon).astype(np.int32)
                cv2.drawContours(
                    normalized_occupied, [polygon], -1,
                    255 if depth % 2 == 0 else 0, thickness=cv2.FILLED,
                )
        known = normalized_classes != 1
        normalized_classes[(normalized_occupied > 0) & known] = 2
        # Keep every original occupied sample even if a contour simplification
        # rounds a narrow corner away.
        original_obstacles = cv2.resize(occupied, output_size, interpolation=cv2.INTER_NEAREST) > 0
        normalized_classes[original_obstacles] = 2
    else:
        normalized_classes = classes

    unknown_pixel = round(
        (0.5 if negate else 0.5) * 255
    )
    pixels = np.empty(normalized_classes.shape, dtype=np.uint8)
    if negate:
        pixels[normalized_classes == 0] = 0
        pixels[normalized_classes == 1] = unknown_pixel
        pixels[normalized_classes == 2] = 255
    else:
        pixels[normalized_classes == 0] = 255
        pixels[normalized_classes == 1] = unknown_pixel
        pixels[normalized_classes == 2] = 0

    already_normalized = bool(config.get("mecanum_normalization"))
    output_yaml = source_yaml if already_normalized else source_yaml.with_name(
        f"{source_yaml.stem}_normalized.yaml"
    )
    output_image = source_image if already_normalized else output_yaml.with_suffix(".pgm")
    normalized_config = dict(config)
    normalized_config["image"] = output_image.name
    normalized_config["resolution"] = float(config.get("resolution", 0.05)) / scale
    normalized_config["mode"] = "trinary"
    normalized_config["mecanum_normalization"] = config.get("mecanum_normalization") or {
        "source": source_yaml.name,
        "scale": scale,
        "method": "occupancy contour simplification with unknown-cell preservation",
    }
    _atomic_write_image(output_image, pixels)
    _atomic_write_yaml(output_yaml, normalized_config)
    return output_yaml
