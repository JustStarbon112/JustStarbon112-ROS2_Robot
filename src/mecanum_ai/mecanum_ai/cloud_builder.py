"""Dựng đám mây điểm 3D thưa từ bản đồ độ sâu đã quy ra mét (thuần numpy, không ROS)."""
from __future__ import annotations

import numpy as np

from .depth_scale import ScaleFit, edge_mask, pixel_rays, sample_map


def grid_pixels(image_w: int, image_h: int, step_px: int, v_min_frac: float = 0.0
                ) -> tuple[np.ndarray, np.ndarray]:
    """Lưới pixel thưa trên ảnh gốc (bước step_px), bỏ phần trên v_min_frac·H nếu muốn."""
    us = np.arange(step_px // 2, image_w, step_px, dtype=np.float64)
    vs = np.arange(max(step_px // 2, int(image_h * v_min_frac)), image_h, step_px, dtype=np.float64)
    uu, vv = np.meshgrid(us, vs)
    return uu.ravel(), vv.ravel()


def build_cloud(depth_map: np.ndarray, fit: ScaleFit, K: np.ndarray, T_base_opt: np.ndarray,
                image_w: int, image_h: int, *, step_px: int = 8, min_range_m: float = 0.25,
                max_range_m: float = 3.0, min_height_m: float = 0.03, max_height_m: float = 0.60,
                voxel_m: float = 0.05, mask: np.ndarray | None = None, row_gain=None,
                edge_rel_thresh: float = 0.0, image_bgr: np.ndarray | None = None):
    """Trả Nx3 (float32) điểm trong base_link sau lọc khoảng cách/độ cao và voxel.

    ``mask`` (tuỳ chọn, bool theo độ phân giải ảnh gốc): pixel True bị bỏ — chỗ nối cho bước AI
    sau (vd. không vẽ người vào map).
    ``edge_rel_thresh`` > 0 (ADR-033): bỏ pixel "bay" ở biên vật (độ sâu nhảy tương đối giữa hai pixel kề > ngưỡng).
    ``image_bgr`` (ảnh bất kỳ độ phân giải): trả thêm màu RGB uint8 (N, 3) theo từng điểm ⇒ ``(points, rgb)``.
    """
    us, vs = grid_pixels(image_w, image_h, step_px)
    if mask is not None:
        keep = ~mask[vs.astype(int), us.astype(int)]
        us, vs = us[keep], vs[keep]
    if edge_rel_thresh > 0:
        emap = edge_mask(fit.depth(depth_map), edge_rel_thresh)
        h, w = emap.shape
        cols = np.clip(np.round((us + 0.5) * w / image_w - 0.5).astype(int), 0, w - 1)
        rows = np.clip(np.round((vs + 0.5) * h / image_h - 0.5).astype(int), 0, h - 1)
        keep = ~emap[rows, cols]
        us, vs = us[keep], vs[keep]
    d = sample_map(depth_map, us, vs, image_w, image_h, window=0)
    z = fit.depth(d)
    if row_gain is not None:  # bù lệch theo hàng ảnh của model (ADR-020)
        z = z * row_gain(vs, K[1, 2], K[1, 1])
    rays = pixel_rays(us, vs, K)
    opt = rays * z[:, None]
    ok = np.isfinite(z) & (z > 0)
    opt = opt[ok]
    us_ok, vs_ok = us[ok], vs[ok]
    base = (T_base_opt[:3, :3] @ opt.T).T + T_base_opt[:3, 3]
    rng = np.hypot(base[:, 0] - T_base_opt[0, 3], base[:, 1] - T_base_opt[1, 3])
    keep = ((rng >= min_range_m) & (rng <= max_range_m)
            & (base[:, 2] >= min_height_m) & (base[:, 2] <= max_height_m))
    if image_bgr is None:
        return voxel_downsample(base[keep], voxel_m).astype(np.float32)
    ih, iw = image_bgr.shape[:2]
    pc = np.clip((us_ok[keep] * iw / image_w).astype(int), 0, iw - 1)
    pr = np.clip((vs_ok[keep] * ih / image_h).astype(int), 0, ih - 1)
    rgb = image_bgr[pr, pc, ::-1].astype(np.float64)
    pts, cols = voxel_downsample(base[keep], voxel_m, values=rgb)
    return pts.astype(np.float32), np.clip(cols, 0, 255).astype(np.uint8)


def voxel_downsample(points: np.ndarray, voxel_m: float, values: np.ndarray | None = None):
    """Giữ trọng tâm của mỗi voxel (cạnh voxel_m); ``values`` (N, k) ⇒ trả thêm trung bình theo voxel."""
    pts = np.asarray(points, dtype=np.float64).reshape((-1, 3))
    if pts.shape[0] == 0 or voxel_m <= 0:
        return pts if values is None else (pts, np.asarray(values, dtype=np.float64).reshape((len(pts), -1)))
    keys = np.floor(pts / voxel_m).astype(np.int64)
    _, inverse, counts = np.unique(keys, axis=0, return_inverse=True, return_counts=True)
    inverse = inverse.ravel()
    sums = np.zeros((counts.size, 3))
    np.add.at(sums, inverse, pts)
    if values is None:
        return sums / counts[:, None]
    vals = np.asarray(values, dtype=np.float64).reshape((len(pts), -1))
    vsum = np.zeros((counts.size, vals.shape[1]))
    np.add.at(vsum, inverse, vals)
    return sums / counts[:, None], vsum / counts[:, None]


def to_pointcloud2_bytes(points: np.ndarray) -> bytes:
    """Nx3 float32 → bytes cho PointCloud2 (fields x,y,z float32, point_step 12)."""
    return np.ascontiguousarray(points, dtype=np.float32).tobytes()
