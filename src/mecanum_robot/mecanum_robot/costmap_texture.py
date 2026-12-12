"""Costmap toàn cục dạng TEXTURE mịn cho RViz chạy llvmpipe (ADR-026) — numpy/OpenCV, không ROS.

Display Map của RViz (texture) lỗi shader trên llvmpipe; mesh theo ô thì răng cưa. Ở đây ta tự dựng ảnh PNG kiểu ảnh mẫu Nav2
rồi dán lên một mặt phẳng COLLADA (``Marker.MESH_RESOURCE``) — RViz lọc texture mịn bằng vật liệu thường.

Ảnh vẽ theo KHOẢNG CÁCH tới vật cản (ô cost 100 của costmap toàn cục, đã gồm mọi lớp), phóng ×``scale`` và làm mịn biên.
ADR-091: palette là LUT RViz/zip dùng chung với tool chỉnh bản đồ, không còn màu pastel đo từ ảnh mẫu:
* đường tường mảnh **magenta (255,0,255)** = khung xương vùng vật cản;
* vùng cách ≤ bán kính inscribed = **cyan (0,255,255)** sát tường;
* (inscribed, inflation_radius] = **đỏ (249,0,6) → tím (127,0,128) → xanh (2,0,253)**;
* ô trống = xám sáng (232,232,232); ô chưa biết = xám xanh (112,137,134).
"""
from __future__ import annotations

import hashlib
from dataclasses import dataclass
from pathlib import Path

import cv2
import numpy as np

from .costmap_palette import (
    RVIZ_COSTMAP_FREE_STANDIN_RGB,
    RVIZ_COSTMAP_INSCRIBED_RGB,
    RVIZ_COSTMAP_LETHAL_RGB,
    RVIZ_COSTMAP_UNKNOWN_RGB,
    active_costmap_byte_rgb,
    costmap_level_to_byte,
    rviz_costmap_byte_rgb,
)

TEXTURE_DIR = Path("/tmp/mecanum_rviz_textures")


def estimate_costmap_radii(levels, resolution: float,
                           default: tuple[float, float] = (0.14, 0.30)) -> tuple[float, float]:
    """Ướng bán kính inscribed/inflation từ chính lưới costmap Nav2 đang phát.

    RViz không được đọc ``nav2_params.yaml`` gốc: sau khi tool chỉnh bản đồ LƯU profile
    mới, Nav2 dùng inflation khác nhưng texture vẫn vẽ dải cũ nếu lấy từ YAML.
    Ướng từ mức cost thực (99 = inscribed, 1..98 = inflation) giúp RViz khớp
    runtime, kể cả khi profile thay đổi mà chưa restart app.
    """
    grid = np.asarray(levels, dtype=np.int16)
    if grid.size == 0 or float(resolution) <= 0:
        return float(default[0]), float(default[1])
    obstacle = (grid >= 100).astype(np.uint8)
    if not obstacle.any():
        return float(default[0]), float(default[1])
    dist = cv2.distanceTransform(1 - obstacle, cv2.DIST_L2, 3) * float(resolution)
    inscribed, inflation = float(default[0]), float(default[1])
    if np.any(grid == 99):
        candidate = float(dist[grid == 99].max())
        if candidate > 0:
            inscribed = candidate
    band = (grid > 0) & (grid < 100)
    if np.any(band):
        candidate = float(dist[band].max())
        if candidate > inscribed:
            inflation = candidate
    return inscribed, inflation


@dataclass(frozen=True)
class TextureStyle:
    """Palette LUT RViz/zip (ADR-091), dùng chung với tool chỉnh bản đồ; mọi màu là RGB uint8."""
    free: tuple = RVIZ_COSTMAP_FREE_STANDIN_RGB   # (232, 232, 232)
    unknown: tuple = RVIZ_COSTMAP_UNKNOWN_RGB     # (112, 137, 134)
    cyan: tuple = RVIZ_COSTMAP_INSCRIBED_RGB      # (0, 255, 255)
    wall: tuple = RVIZ_COSTMAP_LETHAL_RGB         # (255, 0, 255)
    band_inner: tuple = rviz_costmap_byte_rgb(252)  # (249, 0, 6)
    band_mid: tuple = rviz_costmap_byte_rgb(128)    # (127, 0, 128)
    band_outer: tuple = rviz_costmap_byte_rgb(1)    # (2, 0, 253)
    band_edge: tuple = rviz_costmap_byte_rgb(1)     # không thêm màu ngoài LUT
    wall_px: int = 3                       # độ dày đường tường trên ảnh đã phóng (3 px còn rõ sau khử răng cưa)
    grid: tuple = (205, 205, 205)          # lưới mờ trên vùng trống (tuỳ chọn)
    grid_m: float = 0.0                    # mặc định tắt
    spur_px: int = 24                      # tỉa nhánh khung xương ngắn hơn (px ảnh phóng)


def _lerp(a, b, t):
    t = t[..., None]
    return np.asarray(a, np.float32) * (1.0 - t) + np.asarray(b, np.float32) * t


def prune_spurs(skeleton: np.ndarray, length: int) -> np.ndarray:
    """Tỉa nhánh khung xương ngắn hơn ``length`` px (gai do làm mảnh tường dày), giữ thân chính và đầu tường thật.

    Gọt đầu mút ``length`` lần rồi mọc lại ``length`` lần, mỗi lần chỉ trên khung xương gốc và chỉ từ đầu mút còn lại.
    """
    sk = skeleton.astype(np.uint8)
    kernel = np.ones((3, 3), np.float32)
    pruned = sk.copy()
    for _ in range(length):
        neigh = cv2.filter2D(pruned, -1, kernel, borderType=cv2.BORDER_CONSTANT) - pruned
        pruned[(pruned == 1) & (neigh <= 1)] = 0
    grown = pruned.copy()
    for _ in range(length):
        neigh = cv2.filter2D(grown, -1, kernel, borderType=cv2.BORDER_CONSTANT) - grown
        ends = (grown == 1) & (neigh == 1)
        if not ends.any():
            break
        grown |= (cv2.dilate(ends.astype(np.uint8), np.ones((3, 3), np.uint8)) & sk)
    return grown > 0


def render_costmap_texture(levels, resolution: float, inscribed_m: float, inflation_m: float,
                           scale: int = 4, style: TextureStyle = TextureStyle(),
                           origin_xy: tuple = (0.0, 0.0)) -> np.ndarray:
    """Ảnh RGB uint8 (H·scale, W·scale, 3), hàng 0 = mép y NHỎ của lưới (cùng thứ tự OccupancyGrid)."""
    grid = np.asarray(levels, dtype=np.int16)
    h, w = grid.shape
    size = (w * scale, h * scale)
    px_m = resolution / scale
    obstacle = (grid >= 100).astype(np.float32)
    unknown = (grid < 0).astype(np.float32)
    # Phóng có làm mịn: nội suy tuyến tính + Gauss nhẹ rồi ngưỡng 0.5 ⇒ biên tròn, không bậc thang theo ô.
    blur = max(1, scale // 2) * 2 + 1
    obst_up = cv2.GaussianBlur(cv2.resize(obstacle, size, interpolation=cv2.INTER_LINEAR), (blur, blur), 0) >= 0.5
    unknown_up = cv2.resize(unknown, size, interpolation=cv2.INTER_LINEAR) >= 0.5
    dist = cv2.distanceTransform((~obst_up).astype(np.uint8), cv2.DIST_L2, 5) * px_m

    img = np.empty((size[1], size[0], 3), np.float32)
    img[:] = style.free
    band = (dist > inscribed_m) & (dist <= inflation_m)
    t = np.clip((dist - inscribed_m) / max(1e-6, inflation_m - inscribed_m), 0.0, 1.0)
    # Ba điểm màu đo được trên ảnh mục tiêu: đỏ sát cyan → tím giữa dải → xanh-tím mép ngoài.
    # Điểm chuyển 0.35 (đo lưới lát cắt 2026-11-22): dải đỏ-tím mảnh, xanh-tím chiếm phần lớn như Ảnh 1.
    mid_at = 0.35
    colors = np.where(
        (t[..., None] < mid_at),
        _lerp(style.band_inner, style.band_mid, np.clip(t / mid_at, 0.0, 1.0)),
        _lerp(style.band_mid, style.band_outer, np.clip((t - mid_at) / (1.0 - mid_at), 0.0, 1.0)),
    )
    img[band] = colors[band]
    edge = band & (dist > inflation_m - 1.5 * px_m)
    img[edge] = style.band_edge
    img[dist <= inscribed_m] = style.cyan
    if obst_up.any():
        from .map_cleanup import _thin
        skeleton = prune_spurs(_thin(obst_up) > 0, style.spur_px) if style.spur_px > 0 else _thin(obst_up) > 0
        # Vật đặc (khối dày hơn ~2× inscribed) có TÂM MAGENTA như ảnh mục tiêu;
        # tường mảnh vẫn chỉ một đường magenta trên nền cyan.
        solid_k = max(3, int(round(2.0 * inscribed_m / px_m)) | 1)
        core = cv2.morphologyEx(obst_up.astype(np.uint8), cv2.MORPH_OPEN,
                                np.ones((solid_k, solid_k), np.uint8)) > 0
        img[core] = style.wall
        wall = cv2.dilate(skeleton.astype(np.uint8), np.ones((style.wall_px, style.wall_px), np.uint8)) > 0
        img[wall] = style.wall
    if style.grid_m > 0:  # lưới mét mờ trên vùng trống, thẳng hàng với toạ độ map
        free_px = dist > inflation_m
        xs = origin_xy[0] + (np.arange(size[0]) + 0.5) * px_m
        ys = origin_xy[1] + (np.arange(size[1]) + 0.5) * px_m
        on_x = np.abs(xs / style.grid_m - np.round(xs / style.grid_m)) * style.grid_m < 0.6 * px_m
        on_y = np.abs(ys / style.grid_m - np.round(ys / style.grid_m)) * style.grid_m < 0.6 * px_m
        lines = (on_y[:, None] | on_x[None, :]) & free_px
        img[lines] = style.grid
    img[unknown_up & ~obst_up & (dist > inscribed_m)] = style.unknown
    # KHÔNG GaussianBlur ở đây: dữ liệu cost/ô phải giữ nguyên khi phóng to
    # (renderer exact dùng INTER_NEAREST; texture chỉ nội suy biên do phóng ảnh).
    return np.clip(img, 0, 255).astype(np.uint8)


def _cost_to_level(cost: np.ndarray) -> np.ndarray:
    """Bảng dịch Nav2 cost byte → OccupancyGrid (costmap_2d_publisher): 0→0, 1..252→1..98, 253→99, 254→100."""
    c = np.asarray(cost, np.int32)
    out = 1 + (97 * (c - 1)) // 251
    out = np.where(c <= 0, 0, out)
    out = np.where(c == 253, 99, out)
    out = np.where(c >= 254, 100, out)
    return out.astype(np.int16)


def display_inflate_levels(levels, resolution: float, radius_m: float, scaling: float, inscribed_m: float) -> np.ndarray:
    """ADR-138 — CHỈ HIỂN THỊ: ô CHƯA BIẾT (−1, hoặc 99 do Nav2 đặt trong bán kính nội tiếp) nằm trong bán kính inflation quanh
    vật cản (100) được tô màu dải như ô trống ⇒ dải cyan → hồng → lavender bám đều HAI phía tường bao (như ảnh mẫu arXiv).
    Nav2 chạy ``inflate_unknown: false`` nên costmap gốc giữ 255 ở đó — không đổi dữ liệu Nav2, planner không bị ảnh hưởng."""
    grid = np.asarray(levels, dtype=np.int16)
    lethal = grid >= 100
    if not lethal.any() or resolution <= 0:
        return grid.copy()
    dist = cv2.distanceTransform((~lethal).astype(np.uint8), cv2.DIST_L2, 5) * float(resolution)
    band = (dist > 0) & (dist <= radius_m) & ((grid < 0) | (grid == 99))
    if not band.any():
        return grid.copy()
    d = dist[band]
    cost = np.where(d <= inscribed_m, 253,
                    np.clip(np.floor(252.0 * np.exp(-scaling * (d - inscribed_m))), 1, 252)).astype(np.int32)
    out = grid.copy()
    out[band] = _cost_to_level(cost)
    return out


def render_costmap_lut_texture(levels, scale: int = 4, palette: str = "sas") -> np.ndarray:
    """Exact per-cell cost LUT used by SAS Pre-Nav preview (row 0 = ROS y-min)."""
    grid = np.asarray(levels, dtype=np.int16)
    if palette == "rviz":
        lut = np.array([rviz_costmap_byte_rgb(costmap_level_to_byte(level)) for level in range(-1, 101)],
                       dtype=np.uint8)
    else:
        lut = np.array([active_costmap_byte_rgb(costmap_level_to_byte(level)) for level in range(-1, 101)],
                       dtype=np.uint8)
    rgb = lut[np.clip(grid, -1, 100) + 1]
    if scale > 1:
        rgb = cv2.resize(rgb, (rgb.shape[1] * scale, rgb.shape[0] * scale),
                         interpolation=cv2.INTER_NEAREST)
    return np.ascontiguousarray(rgb)


def map_levels_texture(levels, scale: int = 1, style: TextureStyle = TextureStyle()) -> np.ndarray:
    """Nền map trơn: trống xám sáng, vật cản xám đậm, chưa biết màu nền RViz (dùng khi costmap ẩn)."""
    grid = np.asarray(levels, dtype=np.int16)
    img = np.empty(grid.shape + (3,), np.uint8)
    img[:] = style.unknown
    img[(grid >= 0) & (grid < 65)] = style.free
    img[grid >= 65] = (40, 40, 40)
    return cv2.resize(img, (grid.shape[1] * scale, grid.shape[0] * scale), interpolation=cv2.INTER_NEAREST) \
        if scale > 1 else img


DAE_TEMPLATE = """<?xml version="1.0" encoding="utf-8"?>
<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">
  <asset><unit name="meter" meter="1"/><up_axis>Z_UP</up_axis></asset>
  <library_images><image id="tex"><init_from>{png}</init_from></image></library_images>
  <library_effects><effect id="fx"><profile_COMMON>
    <newparam sid="surf"><surface type="2D"><init_from>tex</init_from></surface></newparam>
    <newparam sid="samp"><sampler2D><source>surf</source></sampler2D></newparam>
    <technique sid="common"><lambert>
      <ambient><color>0 0 0 1</color></ambient>
      <diffuse><texture texture="samp" texcoord="UV"/></diffuse>
    </lambert></technique></profile_COMMON></effect></library_effects>
  <library_materials><material id="mat"><instance_effect url="#fx"/></material></library_materials>
  <library_geometries><geometry id="quad"><mesh>
    <source id="pos"><float_array id="pos-a" count="12">0 0 0 {w} 0 0 {w} {h} 0 0 {h} 0</float_array>
      <technique_common><accessor source="#pos-a" count="4" stride="3">
        <param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/></accessor></technique_common></source>
    <source id="nrm"><float_array id="nrm-a" count="3">0 0 1</float_array>
      <technique_common><accessor source="#nrm-a" count="1" stride="3">
        <param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/></accessor></technique_common></source>
    <source id="uv"><float_array id="uv-a" count="8">0 0 1 0 1 1 0 1</float_array>
      <technique_common><accessor source="#uv-a" count="4" stride="2">
        <param name="S" type="float"/><param name="T" type="float"/></accessor></technique_common></source>
    <vertices id="vtx"><input semantic="POSITION" source="#pos"/></vertices>
    <triangles material="m" count="2">
      <input semantic="VERTEX" source="#vtx" offset="0"/><input semantic="NORMAL" source="#nrm" offset="1"/>
      <input semantic="TEXCOORD" source="#uv" offset="2" set="0"/>
      <p>0 0 0 1 0 1 2 0 2 0 0 0 2 0 2 3 0 3</p>
    </triangles></mesh></geometry></library_geometries>
  <library_visual_scenes><visual_scene id="scene"><node id="n"><instance_geometry url="#quad">
    <bind_material><technique_common><instance_material symbol="m" target="#mat">
      <bind_vertex_input semantic="UV" input_semantic="TEXCOORD" input_set="0"/></instance_material></technique_common></bind_material>
  </instance_geometry></node></visual_scene></library_visual_scenes>
  <scene><instance_visual_scene url="#scene"/></scene>
</COLLADA>
"""


def write_textured_quad(rgb: np.ndarray, width_m: float, height_m: float, prefix: str = "costmap",
                        directory: Path = TEXTURE_DIR, keep: int = 6) -> Path:
    """Ghi PNG + COLLADA (1 quad width_m × height_m, gốc ở (0, 0)) với tên theo hash nội dung; trả đường dẫn .dae.

    Ảnh ``rgb`` theo thứ tự OccupancyGrid (hàng 0 = y nhỏ); PNG lưu lật dọc vì texture có v = 0 ở đáy ảnh.
    RViz cache mesh/texture theo URI ⇒ nội dung mới phải có tên mới; chỉ giữ ``keep`` bộ gần nhất.
    """
    directory.mkdir(parents=True, exist_ok=True)
    png_bytes = cv2.imencode(".png", cv2.cvtColor(np.flipud(rgb), cv2.COLOR_RGB2BGR))[1].tobytes()
    digest = hashlib.sha1(png_bytes + DAE_TEMPLATE.encode() + f"{width_m:.4f}x{height_m:.4f}".encode()).hexdigest()[:16]
    stem = f"{prefix}_{digest}"
    dae = directory / f"{stem}.dae"
    if not dae.exists():
        (directory / f"{stem}.png").write_bytes(png_bytes)
        dae.write_text(DAE_TEMPLATE.format(png=f"{stem}.png", w=f"{width_m:.6f}", h=f"{height_m:.6f}"))
    old = sorted(directory.glob(f"{prefix}_*.dae"), key=lambda p: p.stat().st_mtime, reverse=True)[keep:]
    for path in old:
        for suffix in (".dae", ".png"):
            path.with_suffix(suffix).unlink(missing_ok=True)
    return dae
