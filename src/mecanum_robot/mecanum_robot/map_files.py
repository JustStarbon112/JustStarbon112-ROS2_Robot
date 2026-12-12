"""Nhận diện file YAML occupancy map thật trong ~/maps (map_server cần ``image`` + ``resolution`` + ``origin``).

~/maps còn chứa YAML khác: form hình học ảo ``<map>_virtual_forms.yaml`` (ADR-051) … — chúng không được hiện trong danh sách
chọn bản đồ (trước đây dashboard tự chọn file MỚI NHẤT ⇒ chọn nhầm file form ⇒ lỗi ``'image'``).

Map dẫn xuất (``_normalized``, ``_3d``, ``_preclean`` …) chỉ còn hiện nếu map SLAM gốc của nó còn tồn tại.
Khi người dùng xoá map gốc khỏi danh sách SLAM, mọi artifact dẫn xuất của nó cũng biến mất khỏi tool chỉnh bản đồ,
AMCL và Nav2.
"""
from __future__ import annotations

from pathlib import Path

import yaml

NON_MAP_SUFFIXES = ("_virtual_forms.yaml", "_costmap_profile.yaml")
# _normalized_4x là tên mới (Phase 2). _normalized giữ để tương thích cũ.
SLAM_DERIVED_SUFFIXES = (
    "_normalized_4x_normalized_4x",
    "_normalized_4x",
    "_normalized_preclean",
    "_normalized",
    "_preclean",
    "_3d",
    "_nav2",
    "_contour",
)
MAP_ARTIFACT_EXTENSIONS = (".yaml", ".pgm", ".posegraph", ".data", ".bt", ".json", ".geojson")


def is_normalized_map_name(path_or_stem: str | Path) -> bool:
    """True nếu tên map là bản normalized (mọi thế hệ)."""
    stem = Path(path_or_stem).stem
    return "_normalized" in stem


def is_map_resolution_too_fine(resolution_m: float, min_resolution_m: float = 0.01) -> bool:
    return float(resolution_m) < float(min_resolution_m)


def slam_base_stem(stem: str) -> str:
    """Bỏ các hậu tố dẫn xuất để tìm map SLAM gốc của một artifact."""
    changed = True
    while changed:
        changed = False
        for suffix in SLAM_DERIVED_SUFFIXES:
            if stem.endswith(suffix):
                stem = stem[: -len(suffix)]
                changed = True
                break
    return stem


def has_slam_base(path: str | Path, directory: str | Path | None = None) -> bool:
    """Một map còn hợp lệ để hiện nếu gốc SLAM của nó còn file nào đó."""
    p = Path(path)
    directory = Path(directory) if directory is not None else p.parent
    base = slam_base_stem(p.stem)
    # Map gốc luôn hợp lệ nếu chính nó tồn tại.
    if base == p.stem:
        return True
    return any((directory / f"{base}{ext}").is_file() for ext in (".yaml", ".pgm", ".posegraph", ".data"))


def is_occupancy_map_yaml(path: str | Path) -> bool:
    p = Path(path)
    if p.suffix.lower() not in (".yaml", ".yml") or p.name.endswith(NON_MAP_SUFFIXES):
        return False
    try:
        data = yaml.safe_load(p.read_text(encoding="utf-8"))
    except (OSError, UnicodeDecodeError, yaml.YAMLError):
        return False
    return isinstance(data, dict) and all(k in data for k in ("image", "resolution", "origin"))


def list_occupancy_maps(directory: str | Path, require_slam_base: bool = True) -> list[Path]:
    d = Path(directory)
    if not d.is_dir():
        return []
    result = []
    for p in d.glob("*.yaml"):
        if not is_occupancy_map_yaml(p):
            continue
        if require_slam_base and not has_slam_base(p, d):
            continue
        result.append(p)
    return sorted(result, key=lambda p: p.name.lower())


def _map_resolution(path: Path) -> float | None:
    try:
        data = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
        return float(data.get("resolution"))
    except Exception:
        return None


def resolve_logical_map_path(
    base_stem: str,
    directory: str | Path,
    preferred_path: str | Path | None = None,
) -> Path | None:
    """Chọn file map thật tốt nhất cho một base stem.

    Mặc định ưu tiên: normalized_4x > normalized > gốc. ``_preclean`` chỉ là
    fallback cuối cùng khi không còn bản occupancy nào khác — không bao giờ được
    tự động thắng bản người dùng vừa LƯU.
    Bỏ qua double-normalized và map quá mịn (<0.01 m/ô).

    Nếu ``preferred_path`` là occupancy map hợp lệ CÙNG base, trả đúng file đó.
    Dùng sau khi tool chỉnh bản đồ vừa ghi bản normalized mới — nếu vẫn resolve theo
    thứ tự ưu tiên cũ, dashboard sẽ nạp nhầm bản ``_preclean`` cũ và RViz không
    thấy chỉnh sửa (bug 2026-11-24).
    """
    d = Path(directory)
    if preferred_path:
        exact = Path(preferred_path).expanduser().resolve()
        if is_occupancy_map_yaml(exact) and slam_base_stem(exact.stem) == base_stem:
            return exact
    candidates = [p for p in list_occupancy_maps(d) if slam_base_stem(p.stem) == base_stem]
    if not candidates:
        return None
    # ADR-061: `_preclean` không được thắng mặc định. Nếu chỉ còn `_preclean`,
    # score cuối vẫn cho phép dùng nó như fallback có cảnh báo ở tầng gọi.
    priority = ["_normalized_4x", "_normalized", ""]
    sane: list[Path] = []
    for p in candidates:
        if "_normalized_4x_normalized_4x" in p.stem:
            continue
        res = _map_resolution(p)
        if res is not None and res < 0.01:
            continue
        sane.append(p)
    pool = sane or candidates
    def score(p: Path) -> tuple[int, float]:
        stem = p.stem
        for idx, suffix in enumerate(priority):
            if suffix == "":
                if slam_base_stem(stem) == stem:
                    return (idx, -p.stat().st_mtime)
            elif stem.endswith(suffix):
                return (idx, -p.stat().st_mtime)
        return (len(priority), -p.stat().st_mtime)
    pool.sort(key=score)
    return pool[0]


def list_logical_maps(
    directory: str | Path,
    preferred_path: str | Path | None = None,
) -> list[dict[str, str | Path]]:
    """Một entry duy nhất cho mỗi map gốc.

    Trả về dict: {name, path, resolution, stem}. `name` là tên logic hiển thị.
    `path` là file YAML thật sẽ dùng cho AMCL/Nav2. Khi ``preferred_path`` hợp
    lệ, entry cùng base trỏ đúng file đó thay vì file ưu tiên mặc định.
    """
    d = Path(directory)
    maps = list_occupancy_maps(d)
    bases: dict[str, Path] = {}
    for p in maps:
        base = slam_base_stem(p.stem)
        if base in bases:
            continue
        resolved = resolve_logical_map_path(base, d, preferred_path=preferred_path)
        if resolved is not None:
            bases[base] = resolved
    result = []
    for base in sorted(bases):
        p = bases[base]
        res = _map_resolution(p)
        result.append({
            "name": base,
            "path": p,
            "resolution": res if res is not None else 0.05,
            "stem": p.stem,
        })
    return result


def map_artifact_paths(stem: str, directory: str | Path) -> list[Path]:
    """Tất cả artifact liên quan tới một stem map (gốc hoặc dẫn xuất)."""
    d = Path(directory)
    result: list[Path] = []
    for ext in MAP_ARTIFACT_EXTENSIONS:
        candidate = d / f"{stem}{ext}"
        if candidate.is_file():
            result.append(candidate)
    # Các tên đặc biệt không theo <stem><ext>.
    for extra in (f"{stem}_route_graph.geojson", f"{stem}_virtual_forms.yaml", f"{stem}_destinations.json",
                  f"{stem}_nav2.json", f"{stem}_virtual_forms.yaml.bak"):
        candidate = d / extra
        if candidate.is_file():
            result.append(candidate)
    return result


def deletion_stems(stem: str) -> list[str]:
    """Khi xoá một map gốc, xoá thêm các artifact dẫn xuất của nó."""
    stems = [stem]
    # Chỉ map gốc (không phải artifact dẫn xuất) mới kéo theo normalized/3d/preclean.
    if not any(stem.endswith(suffix) for suffix in SLAM_DERIVED_SUFFIXES):
        for suffix in (
            "_normalized_4x",
            "_normalized_4x_normalized_4x",
            "_normalized_4x_preclean",
            "_normalized",
            "_normalized_preclean",
            "_preclean",
            "_3d",
        ):
            stems.append(f"{stem}{suffix}")
    return stems