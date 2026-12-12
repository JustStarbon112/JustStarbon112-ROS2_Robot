"""Tự phân tích map và chọn thông số costmap Nav2 theo hình học, không hard-code theo map cũ.

Module thuần Python (numpy/OpenCV), không Qt. ``analyze_map()`` đo profile;
``recommend_params()`` trả 3 preset + giải thích tiếng Việt.
"""

from __future__ import annotations

import heapq
import math
from dataclasses import dataclass, field
from typing import Any, Iterable, Sequence

import cv2
import numpy as np

from .costmap_preview import CostmapParams, build_cost_grid
from .map_coords import MapMeta, cell_to_world, world_to_cell
from .map_cleanup import FREE, OCCUPIED, UNKNOWN


C_CENTER_MAX = 80
G_MIN = 0.06
MARGIN = 0.03
EDGE_COSTS = (30, 40, 50, 60)
MIN_SNAP_M = 0.10
G_CANDIDATES = (0.04, 0.06, 0.08, 0.10, 0.12, 0.16, 0.20, 0.24)


@dataclass
class Chokepoint:
    row: int
    col: int
    x: float
    y: float
    half_width_m: float
    area_before_m2: float
    area_after_m2: float
    kind: str
    can_rotate: bool


@dataclass
class MapProfile:
    shape: tuple[int, int]
    resolution: float
    origin: tuple[float, float, float]
    footprint: tuple[tuple[float, float], ...]
    inscribed_radius_m: float
    circumscribed_radius_m: float
    free_cells: int
    unknown_cells: int
    occupied_cells: int
    free_components: int
    largest_free_area_m2: float
    clearance_p10_m: float
    clearance_p25_m: float
    clearance_p50_m: float
    clearance_p75_m: float
    min_half_width_m: float
    chokepoints: list[Chokepoint] = field(default_factory=list)
    narrow_gaps_m: list[float] = field(default_factory=list)
    route_node_pixels: list[tuple[int, int]] = field(default_factory=list)
    route_node_world: list[tuple[float, float]] = field(default_factory=list)
    initial_pose_pixel: tuple[int, int] | None = None
    initial_pose_world: tuple[float, float] | None = None
    route_clearance_min_m: float = 0.0
    route_bottleneck_m: float = 0.0
    route_same_component: bool = True
    feasible_geometry: bool = True
    geometry_blocked: bool = False
    warnings: list[str] = field(default_factory=list)
    grid: Any = None
    constants: dict[str, Any] = field(default_factory=dict)


def _meta(shape, resolution, origin):
    return MapMeta(shape[1], shape[0], resolution, (float(origin[0]), float(origin[1]), float(origin[2])))


def _to_pixel(point, shape, resolution, origin, meta):
    """Chấp nhận (col,row) pixel hoặc (x,y) mét."""
    if len(point) < 2:
        return None
    a, b = float(point[0]), float(point[1])
    if (isinstance(point[0], (int, np.integer)) and isinstance(point[1], (int, np.integer))
            and 0 <= int(a) < shape[1] and 0 <= int(b) < shape[0]):
        return int(a), int(b)
    col, row = world_to_cell(a, b, meta)
    if 0 <= col < shape[1] and 0 <= row < shape[0]:
        return col, row
    return None


def _dsu_chokepoints(free, clearance, resolution):
    h, w = free.shape
    cell_area = resolution * resolution
    active = np.zeros(free.size, dtype=bool)
    parent = np.arange(free.size)
    area = np.zeros(free.size, dtype=int)

    def find(x):
        while parent[x] != x:
            parent[x] = parent[parent[x]]
            x = parent[x]
        return x

    cells = [(float(clearance.flat[i]), i) for i in range(free.size) if free.flat[i]]
    cells.sort(key=lambda item: item[0], reverse=True)
    events = []
    for cl, idx in cells:
        if not free.flat[idx]:
            continue
        active[idx] = True
        area[idx] = 1
        parent[idx] = idx
        row, col = divmod(idx, w)
        for dr in (-1, 0, 1):
            for dc in (-1, 0, 1):
                if dr == 0 and dc == 0:
                    continue
                nr, nc = row + dr, col + dc
                if not (0 <= nr < h and 0 <= nc < w):
                    continue
                nidx = nr * w + nc
                if not active[nidx]:
                    continue
                ra, rb = find(idx), find(nidx)
                if ra == rb:
                    continue
                if area[ra] * cell_area >= 0.05 and area[rb] * cell_area >= 0.05:
                    events.append((float(cl), idx, int(area[ra]), int(area[rb])))
                if area[ra] < area[rb]:
                    ra, rb = rb, ra
                parent[rb] = ra
                area[ra] += area[rb]
    return events


def analyze_map(grid, resolution, footprint, route_nodes=None, initial_pose=None, origin=(0.0, 0.0, 0.0)):
    grid = np.asarray(grid)
    if grid.ndim != 2:
        raise ValueError("grid phải là ảnh 2 chiều")
    resolution = float(resolution)
    if resolution <= 0:
        raise ValueError("resolution phải > 0")
    shape = tuple(int(x) for x in grid.shape)
    meta = _meta(shape, resolution, origin)
    footprint = tuple((float(x), float(y)) for x, y in footprint)
    inscribed = float(min(max(abs(p[0]) for p in footprint), max(abs(p[1]) for p in footprint))) if footprint else 0.14
    # footprint may be provided as CostmapParams? keep simple
    circ = max(math.hypot(x, y) for x, y in footprint) if footprint else 0.236

    free = grid == FREE
    occupied = grid == OCCUPIED
    unknown = ~(free | occupied)
    cell_area = resolution * resolution
    free_components = int(cv2.connectedComponents(free.astype(np.uint8), connectivity=8)[0] - 1) if free.any() else 0
    largest_free = 0.0
    main_free = free
    if free.any():
        _, labels, stats, _ = cv2.connectedComponentsWithStats(free.astype(np.uint8), connectivity=8)
        if stats.shape[0] > 1:
            main_label = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
            main_free = labels == main_label
            largest_free = float(stats[main_label, cv2.CC_STAT_AREA] * cell_area)

    clearance = cv2.distanceTransform(free.astype(np.uint8), cv2.DIST_L2, 5) * resolution if free.any() else np.zeros(shape, dtype=np.float32)

    ridge_mask = free & (clearance >= cv2.dilate(clearance.astype(np.float32), np.ones((3, 3), np.uint8)) - 1e-9)
    # ADR-061: chỉ đo ridge trong vùng trống liên thông LỚN NHẤT. Một ô free
    # nhiễu ly lạc (clearance = 1 ô) không được phép biến map 0.4 m thành "bị chặn".
    ridge_mask_main = ridge_mask & main_free
    ridge_vals = clearance[ridge_mask_main]
    if not ridge_vals.size:
        ridge_vals = clearance[ridge_mask]
    if ridge_vals.size:
        p10, p25, p50, p75 = [float(x) for x in np.percentile(ridge_vals, [10, 25, 50, 75])]
    else:
        p10 = p25 = p50 = p75 = 0.0

    events = _dsu_chokepoints(free, clearance, resolution)
    chokepoints = []
    for cl, idx, area_before, area_after in events:
        row, col = divmod(idx, shape[1])
        x, y = cell_to_world(int(col), int(row), meta)
        kind = "BLOCKED" if cl < inscribed else ("TIGHT" if cl < inscribed + MARGIN else "OK")
        chokepoints.append(Chokepoint(
            row=int(row), col=int(col), x=float(x), y=float(y),
            half_width_m=float(cl),
            area_before_m2=float(area_before) * cell_area,
            area_after_m2=float(area_after) * cell_area,
            kind=kind,
            can_rotate=bool(cl * 2.0 >= circ),
        ))
    # sort by half width ascending for "worst first"; keep all but cap for sanity
    chokepoints.sort(key=lambda c: c.half_width_m)
    if len(chokepoints) > 2000:
        chokepoints = chokepoints[:2000]
    # ADR-061: chokepoint DSU chỉ ghi nhận các lần tách/ghép vùng có diện tích
    # ý nghĩa (>= 0.05 m²), nên đây là nguồn đáng tin hơn ridge_min thô.
    chokepoint_min = min(
        (c.half_width_m for c in chokepoints if c.half_width_m > 0.0),
        default=0.0,
    )
    if chokepoint_min > 0.0:
        min_half = float(chokepoint_min)
    elif ridge_vals.size:
        min_half = float(ridge_vals.min())
    else:
        min_half = 0.0

    narrow_gaps = sorted(float(2.0 * c.half_width_m) for c in chokepoints if 2.0 * c.half_width_m < 2.0 * inscribed + 0.05)[:20]

    node_pixels = []
    node_world = []
    for pt in (route_nodes or []):
        px = _to_pixel(pt, shape, resolution, origin, meta)
        if px is not None and free[px[1], px[0]]:
            node_pixels.append(px)
            node_world.append(cell_to_world(px[0], px[1], meta))
    initial_px = None
    initial_world = None
    if initial_pose is not None:
        pt = initial_pose[:2] if isinstance(initial_pose, (tuple, list)) else initial_pose
        px = _to_pixel(pt, shape, resolution, origin, meta)
        if px is not None and free[px[1], px[0]]:
            initial_px = px
            initial_world = cell_to_world(px[0], px[1], meta)

    route_clearance = [float(clearance[p[1], p[0]]) for p in node_pixels]
    route_min = float(min(route_clearance)) if route_clearance else (min_half if min_half > 0 else p10)
    # B: max clearance threshold keeping all nodes in one component
    route_b = 0.0
    same_component = True
    if node_pixels:
        thresholds = sorted(set(round(float(clearance[p[1], p[0]]), 4) for p in node_pixels) | {float(x) for x in np.unique(np.round(clearance[free], 4))})
        # try from high to low
        best = 0.0
        for thr in sorted(thresholds, reverse=True):
            mask = free & (clearance >= thr - 1e-9)
            if not mask.any():
                continue
            n, labels, _, _ = cv2.connectedComponentsWithStats(mask.astype(np.uint8), connectivity=8)
            comps = [int(labels[p[1], p[0]]) for p in node_pixels]
            if len(set(comps)) == 1 and comps[0] != 0:
                best = float(thr)
                break
        route_b = best
        # final same component at B
        mask = free & (clearance >= route_b - 1e-9)
        if mask.any():
            n, labels, _, _ = cv2.connectedComponentsWithStats(mask.astype(np.uint8), connectivity=8)
            comps = [int(labels[p[1], p[0]]) for p in node_pixels]
            same_component = (len(set(comps)) == 1 and comps[0] != 0)
    else:
        route_b = float(min_half if min_half > 0 else p10)
        same_component = True

    geometry_blocked = bool(min_half > 0 and min_half < inscribed)
    feasible = not geometry_blocked
    if node_pixels:
        if any(clearance[p[1], p[0]] < inscribed for p in node_pixels):
            feasible = False
        if not same_component:
            feasible = False
    warnings = []
    if geometry_blocked:
        warnings.append(f"Cổ chai hẹp nhất {min_half:.3f} m < inscribed {inscribed:.2f} m ⇒ tâm xe không đi qua được.")
    elif min_half > 0 and min_half < inscribed + MARGIN:
        warnings.append(f"Cổ chai hẹp nhất {min_half:.3f} m trong [inscribed, inscribed+MARGIN) ⇒ TIGHT, robot đi được nhưng sát.")
    if initial_px is not None and clearance[initial_px[1], initial_px[0]] < inscribed:
        warnings.append("Pose ban đầu nằm trong vùng inscribed.")
    if node_pixels and not same_component:
        warnings.append("Các node route không cùng component clearance.")

    profile = MapProfile(
        shape=shape,
        resolution=resolution,
        origin=(float(origin[0]), float(origin[1]), float(origin[2])),
        footprint=footprint,
        inscribed_radius_m=inscribed,
        circumscribed_radius_m=float(circ),
        free_cells=int(free.sum()),
        unknown_cells=int(unknown.sum()),
        occupied_cells=int(occupied.sum()),
        free_components=free_components,
        largest_free_area_m2=float(largest_free),
        clearance_p10_m=p10,
        clearance_p25_m=p25,
        clearance_p50_m=p50,
        clearance_p75_m=p75,
        min_half_width_m=min_half,
        chokepoints=chokepoints,
        narrow_gaps_m=narrow_gaps,
        route_node_pixels=node_pixels,
        route_node_world=node_world,
        initial_pose_pixel=initial_px,
        initial_pose_world=initial_world,
        route_clearance_min_m=route_min,
        route_bottleneck_m=route_b,
        route_same_component=same_component,
        feasible_geometry=feasible,
        geometry_blocked=geometry_blocked,
        grid=np.asarray(grid).copy(),
        warnings=warnings,
        constants={
            "C_CENTER_MAX": C_CENTER_MAX,
            "G_MIN": G_MIN,
            "MARGIN": MARGIN,
            "EDGE_COSTS": list(EDGE_COSTS),
            "MIN_SNAP_M": MIN_SNAP_M,
        },
    )
    return profile


def _dijkstra(cost, src, dst):
    if src == dst:
        return 0.0
    h, w = cost.shape
    INF = float("inf")
    dist = {src: 0.0}
    pq = [(0.0, src)]
    while pq:
        d, (r, c) = heapq.heappop(pq)
        if (r, c) == dst:
            return d
        if d > dist.get((r, c), INF):
            continue
        for dr in (-1, 0, 1):
            for dc in (-1, 0, 1):
                if dr == 0 and dc == 0:
                    continue
                nr, nc = r + dr, c + dc
                if not (0 <= nr < h and 0 <= nc < w):
                    continue
                if cost[nr, nc] >= 253:
                    continue
                nd = d + max(1.0, float(cost[nr, nc]))
                key = (nr, nc)
                if nd < dist.get(key, INF):
                    dist[key] = nd
                    heapq.heappush(pq, (nd, key))
    return None




def _candidate_feasible(candidate, profile, node_pixels):
    reasons = []
    if candidate["m1"] > C_CENTER_MAX:
        reasons.append(f"m1={candidate['m1']} > C_CENTER_MAX={C_CENTER_MAX}")
    if candidate["g"] < G_MIN:
        reasons.append(f"g={candidate['g']:.3f} < G_MIN={G_MIN:.2f}")
    if profile.geometry_blocked:
        reasons.append("geometry blocked: cổ chai < inscribed")
    if node_pixels and not profile.route_same_component:
        reasons.append("route nodes không cùng component")
    if node_pixels and any(profile.route_clearance_min_m < profile.inscribed_radius_m for _ in [0]):
        pass
    return len(reasons) == 0, reasons


def recommend_params(profile: MapProfile, config=None):
    config = config or {}
    constants = dict(profile.constants)
    if isinstance(config, dict):
        constants.update(config.get("constants", {}) or {})
    cmax = int(constants.get("C_CENTER_MAX", C_CENTER_MAX))
    g_min = float(constants.get("G_MIN", G_MIN))
    margin = float(constants.get("MARGIN", MARGIN))
    edge_costs = tuple(constants.get("EDGE_COSTS", EDGE_COSTS))
    inscribed = float(profile.inscribed_radius_m)
    circ = float(profile.circumscribed_radius_m)
    res = float(profile.resolution)
    origin = profile.origin
    grid = profile.grid
    if grid is None:
        # Không có grid ⇒ không tính được cost; trả preset an toàn hiện tại.
        fallback = CostmapParams(inflation_radius_m=0.34, cost_scaling_factor=10.0)
        return {
            "Gọn (mặc định)": fallback,
            "Giống tác giả": fallback,
            "Tối thiểu": fallback,
            "explanations": {"error": "Thiếu grid trong profile."},
            "candidates": [],
            "profile": profile,
            "feasible": False,
            "geometry_blocked": profile.geometry_blocked,
        }

    choke_positions = [(c.row, c.col) for c in profile.chokepoints]
    node_pixels = profile.route_node_pixels

    # Candidate g values (m), filtered by resolution.
    g_values = sorted(set([round(max(2.0 * res, g), 6) for g in list(G_CANDIDATES) + [2.0 * res]]))
    # ensure 2*res candidate present
    if 2.0 * res not in g_values:
        g_values = sorted(set(g_values) | {round(2.0 * res, 6)})

    candidates = []
    for g in g_values:
        if g <= 0:
            continue
        for edge in edge_costs:
            k = math.log(252.0 / float(edge)) / g
            params = CostmapParams(
                inscribed_radius_m=inscribed,
                inflation_radius_m=inscribed + g,
                cost_scaling_factor=float(k),
                footprint=profile.footprint,
            )
            cost, _ = build_cost_grid(grid, res, (), params, origin=origin, include_virtual=False)
            # m1: max cost at chokepoints and route nodes
            positions = choke_positions + node_pixels
            if profile.initial_pose_pixel is not None:
                positions = positions + [profile.initial_pose_pixel]
            if positions:
                m1 = int(max(cost[r, c] for r, c in positions))
            else:
                m1 = 0
            m2 = int(np.count_nonzero(cost == 0))
            lt = cost < 253
            m3 = float(cost[lt].mean()) if lt.any() else 0.0
            m4 = int(np.count_nonzero(cost >= 128))
            # m5: Dijkstra between consecutive route nodes
            path_costs = []
            if len(node_pixels) >= 2:
                for i in range(len(node_pixels) - 1):
                    src = (node_pixels[i][1], node_pixels[i][0])
                    dst = (node_pixels[i + 1][1], node_pixels[i + 1][0])
                    val = _dijkstra(cost, src, dst)
                    if val is not None:
                        path_costs.append(val)
            m5_max = float(max(path_costs)) if path_costs else 0.0
            m5_mean = float(np.mean(path_costs)) if path_costs else 0.0
            m6 = float(252.0 * math.exp(-k * 0.02))
            reasons = []
            feasible = True
            if m1 > cmax:
                reasons.append(f"m1={m1} > C_CENTER_MAX={cmax}")
                feasible = False
            if g < g_min:
                reasons.append(f"g={g:.3f} < G_MIN={g_min:.2f}")
                feasible = False
            if profile.geometry_blocked:
                reasons.append("geometry blocked")
                feasible = False
            if node_pixels and not profile.route_same_component:
                reasons.append("route nodes không cùng component")
                feasible = False
            if node_pixels and profile.route_clearance_min_m < inscribed:
                reasons.append("route node nằm trong vùng inscribed")
                feasible = False
            # I >= inscribed + 2 cells
            if inscribed + g < inscribed + 2.0 * res - 1e-12:
                reasons.append("I < inscribed + 2 ô")
                feasible = False
            candidates.append({
                "g": float(g),
                "I": float(inscribed + g),
                "k": float(k),
                "edge_cost": int(edge),
                "m1": int(m1),
                "m2_cells": int(m2),
                "m2_m2": float(m2 * res * res),
                "m3": float(m3),
                "m4_cells": int(m4),
                "m4_m2": float(m4 * res * res),
                "m5_max": m5_max,
                "m5_mean": m5_mean,
                "m6_edge_cost": m6,
                "inscribed_over_g": float(inscribed / g) if g > 0 else float("inf"),
                "feasible": feasible,
                "reasons": reasons,
            })

    feasible_candidates = [c for c in candidates if c["feasible"]]

    # Gọn: m1<=cmax, g>=g_min, minimize m4 then m3
    gon_candidates = [c for c in feasible_candidates if c["m1"] <= cmax and c["g"] >= g_min]
    if gon_candidates:
        gon = min(gon_candidates, key=lambda c: (c["m4_m2"], c["m3"]))
    else:
        gon = min(candidates, key=lambda c: (c["m1"], c["m4_cells"])) if candidates else None

    # Giống tác giả: g gần inscribed/0.70
    target_g = inscribed / 0.70 if inscribed > 0 else 0.20
    auth_pool = feasible_candidates if feasible_candidates else candidates
    if auth_pool:
        auth = min(auth_pool, key=lambda c: (abs(c["g"] - target_g), c["edge_cost"] != 50, c["m1"]))
    else:
        auth = None

    # Tối thiểu: g=2*res, edge=60
    min_candidates = [c for c in candidates if abs(c["g"] - 2.0 * res) < 1e-9 and c["edge_cost"] == 60]
    if not min_candidates:
        min_candidates = [c for c in candidates if abs(c["g"] - 2.0 * res) < 1e-9]
    if not min_candidates and candidates:
        min_candidates = [min(candidates, key=lambda c: c["g"])]
    toi = min_candidates[0] if min_candidates else None

    def to_params(cand):
        if cand is None:
            return CostmapParams(inflation_radius_m=inscribed + 0.2, cost_scaling_factor=10.0, footprint=profile.footprint)
        return CostmapParams(
            inscribed_radius_m=inscribed,
            inflation_radius_m=float(cand["I"]),
            cost_scaling_factor=float(cand["k"]),
            footprint=profile.footprint,
        )

    def explain(cand, name):
        if cand is None:
            return f"{name}: không có ứng viên khả thi."
        return (f"{name}: I={cand['I']:.3f} m, k={cand['k']:.2f}, edge={cand['edge_cost']}; "
                f"m1={cand['m1']} (cost tại cổ chai), m4={cand['m4_m2']:.3f} m² (cost>=128), "
                f"mean cost={cand['m3']:.1f}.")

    presets = {
        "Gọn (mặc định)": to_params(gon),
        "Giống tác giả": to_params(auth),
        "Tối thiểu": to_params(toi),
    }
    preset_meta = {
        "Gọn (mặc định)": {"candidate": gon, "explanation": explain(gon, "Gọn")},
        "Giống tác giả": {"candidate": auth, "explanation": explain(auth, "Giống tác giả")},
        "Tối thiểu": {"candidate": toi, "explanation": explain(toi, "Tối thiểu")},
    }
    for name, meta in preset_meta.items():
        presets.setdefault(name + "_meta", meta)
    # store meta under separate key to avoid breaking CostmapParams consumers
    presets["explanations"] = {name: meta["explanation"] for name, meta in preset_meta.items()}
    presets["candidates"] = candidates
    presets["profile"] = profile
    presets["feasible"] = bool(feasible_candidates) and not profile.geometry_blocked
    presets["geometry_blocked"] = profile.geometry_blocked
    presets["constants"] = constants
    return presets
