"""Shared RGB palette for Nav2 costmaps in RViz and the dashboard."""

from __future__ import annotations


def costmap_cost_rgb(value: int) -> tuple[int, int, int]:
    """Alias của LUT RViz/zip chuẩn cho byte costmap 0..255 (ADR-091).

    Dùng cho cloud, mesh ``palette="rviz"``, canvas dashboard và legend tool chỉnh bản đồ.
    :func:`costmap_byte_rgb` chỉ còn là palette pastel cũ để regression ADR-072/083.
    """
    return rviz_costmap_byte_rgb(value)


def costmap_level_to_byte(level: int) -> int:
    """Ánh xạ OccupancyGrid 0..100 sang byte Nav2 để dùng cùng LUT RViz/zip (ADR-091)."""
    level = max(-1, min(100, int(level)))
    if level < 0:
        return 255
    if level <= 0:
        return 0
    if level >= 100:
        return 254
    if level == 99:
        return 253
    return max(1, min(252, round(level * 252.0 / 98.0)))


def costmap_level_rgb(level: int) -> tuple[int, int, int]:
    return costmap_cost_rgb(costmap_level_to_byte(level))


def costmap_byte_rgb(value: int) -> tuple[int, int, int]:
    """Palette pastel CŨ của byte costmap Nav2 0..255 — chỉ giữ để regression ADR-072/083.

    ADR-091: RViz, cloud, mesh, canvas và legend đã chuyển sang :func:`rviz_costmap_byte_rgb`;
    hàm này không còn là nguồn màu runtime. Nhận TRỰC TIẾP byte costmap: 0 trống,
    1..252 dải pastel hồng→xanh tím, 253 cyan pastel, 254 tím pastel, 255 nền tối.
    """
    cost = max(0, min(255, int(value)))
    if cost == 0:
        return (232, 232, 232)
    if cost == 255:
        return (46, 46, 49)
    if cost == 254:
        return (147, 45, 157)
    if cost == 253:
        return (154, 239, 248)
    # 1..252: hồng đỏ (252) -> xanh tím (1), nội suy tuyến tính theo cost.
    t = (cost - 1) / 251.0
    red = int(round(110 + (175 - 110) * t))
    green = int(round(73 + (85 - 73) * t))
    blue = int(round(170 + (100 - 170) * t))
    return (red, green, blue)


def _lerp_anchors(
    value: int,
    anchors: tuple[tuple[int, tuple[int, int, int]], ...],
) -> tuple[int, int, int]:
    """Nội suy RGB giữa các mốc đã sort; dùng chung cho 2 palette tách riêng."""
    if value <= anchors[0][0]:
        return anchors[0][1]
    if value >= anchors[-1][0]:
        return anchors[-1][1]
    for (low, rgb_low), (high, rgb_high) in zip(anchors, anchors[1:]):
        if low <= value <= high:
            if high == low:
                return rgb_low
            t = (value - low) / float(high - low)
            return tuple(
                int(round(rgb_low[i] + (rgb_high[i] - rgb_low[i]) * t))
                for i in range(3)
            )
    return anchors[-1][1]


# ADR-073/074: bảng màu gốc Sherif Fathey lấy từ GIF/plugin, giữ lại chỉ để đối chiếu.
# Nó trùng/gần RViz (CIE76 nhỏ nhất 1.8) nên KHÔNG còn được dùng để vẽ; PATH hiển thị
# giờ đi qua virtual_distinct_rgb() bên dưới.
VIRTUAL_POLYGON_ANCHORS: tuple[tuple[int, tuple[int, int, int]], ...] = (
    (1, (36, 252, 255)),
    (50, (36, 252, 255)),
    (128, (72, 252, 170)),
    (200, (252, 252, 170)),
    (253, (72, 252, 255)),
    (254, (180, 72, 170)),
)


def virtual_polygon_rgb(cost: int) -> tuple[int, int, int]:
    """Màu hiển thị cho MỌI hình Virtual Layer — alias của Virtual Distinct (ADR-074).

    Byte cost không đổi; chỉ RGB hiển thị. Giữ tên hàm cũ để dashboard/canvas không
    phải sửa imports, nhưng bảng màu cũ (trùng/gần RViz) không còn được dùng.
    """
    return virtual_distinct_rgb(cost)


# ADR-073: palette hiển thị cho vùng ảo trong preview Costmap Studio. Xuất phát từ
# palette Sherif Fathey nhưng dịch các mốc trùng/gần trùng RViz sang hue khác.
# Đo CIE76: mọi cost 1..254 cách mọi màu RViz >=25.1; các mốc cách nhau >=46.5.
VIRTUAL_DISTINCT_ANCHORS: tuple[tuple[int, tuple[int, int, int]], ...] = (
    (1, (0, 170, 190)),     # teal
    (50, (0, 215, 150)),    # xanh ngọc
    (128, (100, 230, 60)),  # xanh lá chanh
    (200, (255, 205, 60)),  # vàng hổ phách
    (253, (255, 120, 0)),   # cam
    (254, (225, 35, 160)),  # magenta hồng
)


def virtual_distinct_rgb(cost: int) -> tuple[int, int, int]:
    """Palette virtual riêng cho preview, không trùng dải RViz (ADR-073)."""
    return _lerp_anchors(max(0, min(254, int(cost))), VIRTUAL_DISTINCT_ANCHORS)


# LUT "RViz costmap" chuẩn, dùng để đối chiếu với file .rviz trong 2 zip.
# Nguồn: nav2_costmap_2d/src/costmap_2d_publisher.cpp (cost byte → OccupancyGrid 0..100)
# và rviz_default_plugins/src/.../palette_builder.cpp::makeCostmapPalette().
# RViz để cost 0 trong suốt (alpha=0); preview RGB không có alpha nên dùng nền xám nhạt.
RVIZ_COSTMAP_FREE_STANDIN_RGB = (232, 232, 232)
RVIZ_COSTMAP_UNKNOWN_RGB = (112, 137, 134)   # 0x70, 0x89, 0x86
RVIZ_COSTMAP_INSCRIBED_RGB = (0, 255, 255)   # level 99 — cyan
RVIZ_COSTMAP_LETHAL_RGB = (255, 0, 255)      # level 100 — purple


def rviz_costmap_byte_rgb(value: int) -> tuple[int, int, int]:
    """LUT RGB tương đương `Color Scheme: costmap` của RViz cho byte cost Nav2."""
    cost = max(0, min(255, int(value)))
    if cost == 0:
        return RVIZ_COSTMAP_FREE_STANDIN_RGB
    if cost == 255:
        return RVIZ_COSTMAP_UNKNOWN_RGB
    if cost == 253:
        level = 99
    elif cost == 254:
        level = 100
    elif 1 <= cost <= 252:
        level = 1 + (97 * (cost - 1)) // 251
    else:
        return RVIZ_COSTMAP_FREE_STANDIN_RGB
    if 1 <= level <= 98:
        v = (255 * level) // 100
        return (v, 0, 255 - v)
    if level == 99:
        return RVIZ_COSTMAP_INSCRIBED_RGB
    return RVIZ_COSTMAP_LETHAL_RGB


# Palette canonical của SAS Pre-Nav Editor (ADR-096), dùng cho runtime RViz để
# texture/mesh khớp đúng màu người dùng đã duyệt trong editor.
SAS_COSTMAP_FREE_RGB = (254, 254, 254)
SAS_COSTMAP_UNKNOWN_RGB = (176, 176, 168)
# ADR-137: đo pixel ảnh tham chiếu arXiv "Natural-Language to Nav2" — đồng bộ pre_nav_palette.js (cùng byte).
SAS_COSTMAP_LETHAL_RGB = (69, 9, 73)
SAS_COSTMAP_INSCRIBED_RGB = (195, 251, 253)
SAS_COSTMAP_INFL_NEAR_RGB = (222, 182, 200)
SAS_COSTMAP_INFL_MID_RGB = (218, 182, 204)        # cuối dải hồng (t = 0.43)
SAS_COSTMAP_INFL_FAR_START_RGB = (204, 181, 221)  # đầu dải lavender (t = 0.43) — hai tông tách bạch như ảnh mẫu
SAS_COSTMAP_INFL_FAR_RGB = (200, 181, 225)
SAS_INFL_MID_T = 0.43
# (inflation_radius_m, cost_scaling_factor, inscribed_m) — None ⇒ đọc nav2_params.yaml một lần
_INFL_PARAMS = None


def _js_round(x: float) -> int:
    """Math.round của JS (làm tròn .5 lên) — để LUT Python trùng từng byte với JS."""
    import math
    return int(math.floor(x + 0.5))


def _lerp(a, b, t: float) -> tuple[int, int, int]:
    t = max(0.0, min(1.0, t))
    return tuple(_js_round(a[i] + (b[i] - a[i]) * t) for i in range(3))


def sas_inflation_params() -> tuple[float, float, float]:
    """Tham số inflation Nav2 thật (global costmap) — màu dải theo khoảng cách cần đúng R, k, r_ins."""
    global _INFL_PARAMS
    if _INFL_PARAMS is None:
        try:
            from .costmap_preview import load_costmap_params
            p = load_costmap_params()
            _INFL_PARAMS = (float(p.inflation_radius_m), float(p.cost_scaling_factor), float(p.inscribed_radius_m))
        except Exception:  # noqa: BLE001 — thiếu file ⇒ giá trị nav2_params hiện tại
            _INFL_PARAMS = (0.34, 10.0, 0.14)
    return _INFL_PARAMS


def sas_inflation_fraction(cost: int, params: tuple[float, float, float] | None = None) -> float:
    """t = ln(252/cost) / (k·(R − r_ins)) ∈ [0, 1]: 0 sát inscribed, 1 mép ngoài dải (giống ``inflationFraction`` JS)."""
    import math
    radius, scaling, inscribed = params or sas_inflation_params()
    span = scaling * max(1e-6, radius - inscribed)
    c = max(1, min(252, int(cost)))
    return max(0.0, min(1.0, math.log(252.0 / c) / span))


def sas_costmap_byte_rgb(value: int, params: tuple[float, float, float] | None = None) -> tuple[int, int, int]:
    """Byte cost 0..255 -> đúng màu SAS ``pre_nav_palette.js`` (ADR-137: dải inflation theo khoảng cách)."""
    cost = max(0, min(255, int(value)))
    if cost == 0:
        return SAS_COSTMAP_FREE_RGB
    if cost >= 255:
        return SAS_COSTMAP_UNKNOWN_RGB
    if cost >= 254:
        return SAS_COSTMAP_LETHAL_RGB
    if cost >= 253:
        return SAS_COSTMAP_INSCRIBED_RGB
    t = sas_inflation_fraction(cost, params)
    if t <= SAS_INFL_MID_T:
        return _lerp(SAS_COSTMAP_INFL_NEAR_RGB, SAS_COSTMAP_INFL_MID_RGB, t / SAS_INFL_MID_T)
    return _lerp(SAS_COSTMAP_INFL_FAR_START_RGB, SAS_COSTMAP_INFL_FAR_RGB, (t - SAS_INFL_MID_T) / (1.0 - SAS_INFL_MID_T))


def sas_costmap_level_rgb(level: int) -> tuple[int, int, int]:
    """OccupancyGrid level (-1, 0..100) -> màu SAS (qua byte cost, cùng ``render_costmap_lut_texture``)."""
    return sas_costmap_byte_rgb(costmap_level_to_byte(level))


def active_costmap_byte_rgb(value: int) -> tuple[int, int, int]:
    """Runtime palette; SAS is canonical, RViz LUT remains available for comparison."""
    import os

    if os.environ.get("MECANUM_COSTMAP_PALETTE", "sas").strip().lower() in ("rviz", "zip"):
        return rviz_costmap_byte_rgb(value)
    return sas_costmap_byte_rgb(value)


def costmap_cloud_payload(data, width: int, height: int, resolution: float,
                          origin_x: float, origin_y: float, yaw: float,
                          z: float = 0.015, max_cells: int = 250_000, cell_m: float = 0.025) -> bytes:
    """PointCloud2 payload ``<fffI`` (x, y, z, rgb) cho mọi ô costmap > 0 — numpy, ADR-023.

    Không lấy mẫu thưa tới ``max_cells`` ô (trước: Python lặp từng ô và lấy mẫu để giữ ≤ 25k điểm ⇒
    lốm đốm/nhấp nháy). Chỉ lưới lớn hơn mới lấy mẫu đều theo bước nguyên.
    """
    import math

    import numpy as np

    # Costmap mịn hơn ô hiển thị (vd. 0.0125 m theo map chuẩn hoá): gộp k×k bằng MAX — giữ mọi ô tường/cyan,
    # ô vuông RViz khớp đúng cell_m, số điểm giảm k² (78k → ~20k) ⇒ llvmpipe vẽ nhẹ, không chồng ô.
    values, resolution = pool_to_cell(np.asarray(data, dtype=np.int16).reshape(height, width), resolution, cell_m)
    height, width = values.shape
    step = max(1, math.ceil(math.sqrt((width * height) / float(max_cells))))
    sampled = values[::step, ::step]
    rows, cols = np.nonzero(sampled > 0)
    if rows.size == 0:
        return b""
    levels = sampled[rows, cols]
    local_x = (cols * step + 0.5 * step) * resolution
    local_y = (rows * step + 0.5 * step) * resolution
    c, s = math.cos(yaw), math.sin(yaw)
    lut = np.zeros(256, dtype=np.uint32)
    for cost in range(256):
        red, green, blue = costmap_cost_rgb(cost)
        lut[cost] = (red << 16) | (green << 8) | blue
    cost_bytes = np.vectorize(costmap_level_to_byte)(np.clip(levels, -1, 100)).astype(np.int64)
    out = np.empty(rows.size, dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("rgb", "<u4")])
    out["x"] = origin_x + c * local_x - s * local_y
    out["y"] = origin_y + s * local_x + c * local_y
    out["z"] = z
    out["rgb"] = lut[cost_bytes]
    return out.tobytes()


def pool_to_cell(values, resolution: float, cell_m: float = 0.025):
    """Gộp lưới mịn hơn ``cell_m`` về ô ``cell_m`` bằng MAX (giữ ô tường/cyan). Trả (lưới, độ phân giải mới)."""
    import numpy as np

    values = np.asarray(values, dtype=np.int16)
    k = max(1, int(round(cell_m / resolution))) if cell_m > 0 and resolution < 0.75 * cell_m else 1
    if k == 1:
        return values, resolution
    height, width = values.shape
    values = np.pad(values, ((0, -height % k), (0, -width % k)), constant_values=-1)
    values = values.reshape(values.shape[0] // k, k, values.shape[1] // k, k).max(axis=(1, 3))
    return values, resolution * k


def costmap_rectangles(values):
    """Phủ mọi ô > 0 bằng hình chữ nhật cùng giá trị: gộp dải theo hàng (run-length) rồi nối dọc các dải giống hệt.

    Trả mảng (N, 5) int: (cột_đầu, hàng_đầu, cột_cuối_loại_trừ, hàng_cuối_loại_trừ, giá_trị). Không chồng nhau.
    """
    import numpy as np

    grid = np.asarray(values)
    height, width = grid.shape
    rects = []
    open_runs = {}  # (x0, x1, v) -> hàng bắt đầu
    for y in range(height):
        row = grid[y]
        change = np.flatnonzero(np.diff(row)) + 1
        starts = np.concatenate(([0], change))
        ends = np.concatenate((change, [width]))
        current = {}
        for x0, x1 in zip(starts.tolist(), ends.tolist()):
            v = int(row[x0])
            if v > 0:
                key = (x0, x1, v)
                current[key] = open_runs.get(key, y)
        for key, y0 in open_runs.items():
            if key not in current:
                rects.append((key[0], y0, key[1], y, key[2]))
        open_runs = current
    rects.extend((k[0], y0, k[1], height, k[2]) for k, y0 in open_runs.items())
    return np.array(rects, dtype=np.int32).reshape(-1, 5)


def demo_costmap_rgba(level: int) -> tuple[float, float, float, float]:
    """Bảng màu HIỂN THỊ kiểu ảnh mẫu Nav2 (chỉ để vẽ; tham số Nav2 không đổi).

    100 (tường) tím (255, 0, 255) α 1 · 99 (inscribed) cyan (0, 255, 255) α 1 · 1–98 (inflation) dải tím → xanh tím
    nhạt dần ra ngoài (không còn đỏ/nâu như bảng RViz khi inflation cho chi phí cao) · ≤ 0 trong suốt.
    """
    if level >= 100:
        return (1.0, 0.0, 1.0, 1.0)
    if level == 99:
        return (0.0, 1.0, 1.0, 1.0)
    if level <= 0:
        return (0.0, 0.0, 0.0, 0.0)
    t = (min(level, 98) - 1) / 97.0               # 0 ở mép ngoài, 1 sát dải cyan
    inner, outer = (125, 80, 230), (70, 60, 170)
    r, g, b = (outer[i] + (inner[i] - outer[i]) * t for i in range(3))
    return (r / 255.0, g / 255.0, b / 255.0, 0.35 + 0.5 * t)


def costmap_mesh_arrays(data, width: int, height: int, resolution: float, origin_x: float, origin_y: float,
                        yaw: float, z: float = 0.01, alpha: float = 0.8, cell_m: float = 0.025,
                        palette: str = "rviz", crop=None, solid_rgba=None):
    """Lưới tam giác tô màu (TRIANGLE_LIST) cho costmap — chạy trên llvmpipe, mịn như texture (ADR-023).

    ``palette``: ``rviz`` (mặc định ADR-091, LUT zip/RViz, α = ``alpha``) hoặc ``demo`` (``demo_costmap_rgba``, α theo mức × ``alpha``).
    ``crop``: (cột0, hàng0, cột1, hàng1) theo ô của lưới GỐC — chỉ vẽ phần trong cửa sổ (vd. 2×2 m quanh robot).
    Trả (đỉnh float32 (6N, 3), màu RGBA float32 (6N, 4)); ô ≤ 0 bỏ.
    """
    import math

    import numpy as np

    values = np.asarray(data, dtype=np.int16).reshape(height, width)
    if crop is not None:
        c0, r0, c1, r1 = (int(v) for v in crop)
        c0, r0 = max(0, c0), max(0, r0)
        c1, r1 = min(width, c1), min(height, r1)
        values = values[r0:r1, c0:c1] if c1 > c0 and r1 > r0 else values[:0, :0]
        origin_shift = (c0 * resolution, r0 * resolution)
    else:
        origin_shift = (0.0, 0.0)
    if values.size == 0:
        return np.zeros((0, 3), np.float32), np.zeros((0, 4), np.float32)
    values, res = pool_to_cell(values, resolution, cell_m)
    rects = costmap_rectangles(values)
    if len(rects) == 0:
        return np.zeros((0, 3), np.float32), np.zeros((0, 4), np.float32)
    x0, y0, x1, y1 = (rects[:, i].astype(np.float64) * res for i in range(4))
    x0, x1 = x0 + origin_shift[0], x1 + origin_shift[0]
    y0, y1 = y0 + origin_shift[1], y1 + origin_shift[1]
    # 2 tam giác / hình chữ nhật: (x0,y0)(x1,y0)(x1,y1) + (x0,y0)(x1,y1)(x0,y1) — ngược chiều kim đồng hồ.
    lx = np.stack([x0, x1, x1, x0, x1, x0], axis=1).ravel()
    ly = np.stack([y0, y0, y1, y0, y1, y1], axis=1).ravel()
    c, s = math.cos(yaw), math.sin(yaw)
    xyz = np.empty((lx.size, 3), np.float32)
    xyz[:, 0] = origin_x + c * lx - s * ly
    xyz[:, 1] = origin_y + s * lx + c * ly
    xyz[:, 2] = z
    if solid_rgba is not None:  # một màu cho mọi ô > 0 (vd. vật cản mới trong ô cục bộ)
        lut = np.tile(np.array(solid_rgba, np.float32), (101, 1))
    elif palette == "demo":
        lut = np.array([demo_costmap_rgba(level) for level in range(101)], np.float32)
        lut[:, 3] *= alpha
    elif palette in ("sas", "active"):
        lut = np.ones((101, 4), np.float32)
        lut[:, :3] = np.array([active_costmap_byte_rgb(costmap_level_to_byte(level)) for level in range(101)],
                              np.float32) / 255.0
        lut[:, 3] = alpha
    else:
        lut = np.ones((101, 4), np.float32)
        lut[:, :3] = np.array([costmap_cost_rgb(costmap_level_to_byte(level)) for level in range(101)],
                              np.float32) / 255.0
        lut[:, 3] = alpha
    rgba = lut[np.clip(rects[:, 4], 0, 100)]
    return xyz, np.repeat(rgba, 6, axis=0)


def new_obstacle_halo_mask(local_levels, local_resolution: float, seed_mask, radius_m: float):
    """Inflation halo around *new* local obstacle cells, using real local cost data.

    Only cells already present in the Nav2 local costmap are returned; this
    function never invents an obstacle or a radius.  The seed mask is the
    output of :func:`new_obstacle_mask`, so static walls already present in the
    global map are excluded before the halos are computed.
    """
    import cv2
    import numpy as np

    levels = np.asarray(local_levels, dtype=np.int16)
    seed = np.asarray(seed_mask, dtype=bool)
    if seed.shape != levels.shape or not seed.any() or float(radius_m) <= 0:
        return np.zeros(levels.shape, dtype=bool)
    distance = cv2.distanceTransform((~seed).astype(np.uint8), cv2.DIST_L2, 5)
    # Only inflation/soft cells become the halo; a static wall that happens to
    # be nearby must keep the static palette, not turn into a dynamic accent.
    return (levels > 0) & (levels < 99) & (~seed) & (distance * float(local_resolution) <= float(radius_m))


def new_obstacle_mask(local_levels, local_resolution: float, local_origin, map_from_local,
                      global_levels, global_resolution: float, global_origin):
    """Ô cục bộ là vật cản MỚI: cục bộ ≥ 99 (vật cản/inscribed) mà costmap toàn cục tại cùng vị trí < 99.

    ``local_origin``/``global_origin`` = (x, y, yaw) của lưới trong frame của nó; ``map_from_local`` = (tx, ty, yaw) biến đổi
    frame cục bộ (odom) → map. Tường đã có trong map, lệch do AMCL ít hơn bán kính inscribed (nằm trong dải cyan toàn cục),
    bị bỏ ⇒ không vẽ tường đôi. Ô rơi ngoài lưới toàn cục coi toàn cục = 0 (giữ). Trả mảng bool cùng kích thước lưới cục bộ.
    """
    import math

    import numpy as np

    local = np.asarray(local_levels, dtype=np.int16)
    glob = np.asarray(global_levels, dtype=np.int16)
    rows, cols = np.indices(local.shape)
    lx, ly = (cols + 0.5) * local_resolution, (rows + 0.5) * local_resolution
    ox, oy, oyaw = local_origin
    px = ox + math.cos(oyaw) * lx - math.sin(oyaw) * ly           # frame cục bộ (odom)
    py = oy + math.sin(oyaw) * lx + math.cos(oyaw) * ly
    tx, ty, tyaw = map_from_local
    mx = tx + math.cos(tyaw) * px - math.sin(tyaw) * py           # frame map
    my = ty + math.sin(tyaw) * px + math.cos(tyaw) * py
    gx0, gy0, gyaw = global_origin
    dx, dy = mx - gx0, my - gy0
    gc = np.floor((math.cos(gyaw) * dx + math.sin(gyaw) * dy) / global_resolution).astype(np.int64)
    gr = np.floor((-math.sin(gyaw) * dx + math.cos(gyaw) * dy) / global_resolution).astype(np.int64)
    inside = (gc >= 0) & (gr >= 0) & (gc < glob.shape[1]) & (gr < glob.shape[0])
    at_global = np.zeros(local.shape, np.int16)
    at_global[inside] = glob[gr[inside], gc[inside]]
    return (local >= 99) & (at_global < 99)


RENDER_MODES = ("auto", "mesh", "cloud", "grid")


def costmap_render_mode(setting: str = "auto", software_gl: bool = False,
                        legacy_cloud_enabled: bool = False) -> str:
    """Cách vẽ costmap trong RViz (ADR-023): ``mesh`` | ``cloud`` | ``grid``.

    Display Map của RViz (``grid``, texture mịn) dùng shader bảng màu 8-bit ``indexed_8bit_image`` — trên llvmpipe
    (WSLg, ``graphics.py``) shader KHÔNG link được ⇒ không vẽ gì. ``auto``: llvmpipe ⇒ ``mesh`` (lưới tam giác tô màu,
    vật liệu thường, mịn như texture); GPU ⇒ ``grid``. ``cloud`` (PointCloud2 ô vuông) chỉ khi ép tay.
    Env ``MECANUM_COSTMAP_RENDER`` (auto|mesh|cloud|grid) thắng tham số khi đặt.
    """
    import os

    env = os.environ.get("MECANUM_COSTMAP_RENDER", "").strip().lower()
    value = env if env in RENDER_MODES else (setting or "auto").strip().lower()
    if legacy_cloud_enabled and value == "auto":
        return "cloud"
    if value in ("mesh", "cloud", "grid"):
        return value
    return "mesh" if software_gl else "grid"
