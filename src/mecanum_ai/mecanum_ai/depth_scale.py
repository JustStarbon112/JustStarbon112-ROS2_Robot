"""Quy độ sâu tương đối (Depth Anything V2) ra mét bằng điểm LiDAR 2D + mặt sàn.

Depth Anything xuất *inverse depth tương đối* ``d`` (affine-invariant): với độ sâu
quang học thật ``Z`` (mét, trục z của camera_optical_frame) ta có xấp xỉ
``1/Z = a·d + b`` trong một khung ảnh. Hệ số ``a, b`` được fit bằng RANSAC trên các
điểm LiDAR chiếu vào ảnh (biết chính xác Z), tuỳ chọn bổ sung điểm sàn (biết Z nhờ
hình học: chiều cao + góc camera).

Module thuần numpy (không ROS) để test được.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

import numpy as np


@dataclass(frozen=True)
class ScaleFit:
    a: float              # 1/Z = a*d + b
    b: float
    rms_rel: float        # sai số tương đối RMS trên inlier (|Zp-Z|/Z)
    inliers: int
    anchors: int

    def depth(self, d: np.ndarray) -> np.ndarray:
        """Độ sâu mét; NaN nơi mô hình cho inverse-depth ≤ 0."""
        inv = self.a * np.asarray(d, dtype=np.float64) + self.b
        with np.errstate(divide="ignore", invalid="ignore"):
            z = np.where(inv > 1e-6, 1.0 / inv, np.nan)
        return z


def _lstsq(d: np.ndarray, inv_z: np.ndarray, w: Optional[np.ndarray] = None) -> tuple[float, float]:
    A = np.column_stack((d, np.ones_like(d)))
    if w is not None:
        sw = np.sqrt(w)
        A = A * sw[:, None]
        inv_z = inv_z * sw
    (a, b), *_ = np.linalg.lstsq(A, inv_z, rcond=None)
    return float(a), float(b)


def fit_inverse_depth(d: np.ndarray, z: np.ndarray, *, weights: Optional[np.ndarray] = None,
                      min_points: int = 12, inlier_tol_rel: float = 0.08, iterations: int = 120,
                      min_inlier_ratio: float = 0.5, seed: int = 0) -> Optional[ScaleFit]:
    """Fit ``1/Z = a·d + b`` bằng RANSAC 2 điểm + bình phương tối thiểu trên inlier.

    Trả ``None`` (không đoán) khi quá ít điểm, mô hình không hợp lệ (a ≤ 0: vật gần hơn
    phải có d lớn hơn) hoặc tỉ lệ inlier thấp.
    """
    d = np.asarray(d, dtype=np.float64).ravel()
    z = np.asarray(z, dtype=np.float64).ravel()
    w = None if weights is None else np.asarray(weights, dtype=np.float64).ravel()
    ok = np.isfinite(d) & np.isfinite(z) & (z > 0.05)
    if w is not None:
        ok &= np.isfinite(w) & (w > 0)
    d, z = d[ok], z[ok]
    w = None if w is None else w[ok]
    n = d.size
    if n < min_points or np.ptp(d) < 1e-6:
        return None
    inv_z = 1.0 / z
    rng = np.random.default_rng(seed)
    best_mask, best_count, best_ab = None, -1, (0.0, 0.0)
    for _ in range(iterations):
        i, j = rng.choice(n, size=2, replace=False)
        if abs(d[i] - d[j]) < 1e-9:
            continue
        a = (inv_z[i] - inv_z[j]) / (d[i] - d[j])
        if a <= 0:
            continue
        b = inv_z[i] - a * d[i]
        pred = a * d + b
        with np.errstate(divide="ignore", invalid="ignore"):
            rel = np.abs(np.where(pred > 1e-6, 1.0 / pred, np.inf) - z) / z
        mask = rel < inlier_tol_rel
        count = int(mask.sum() if w is None else (w * mask).sum())
        if count > best_count:
            best_mask, best_count, best_ab = mask, count, (a, b)
    if best_mask is None or best_mask.sum() < max(min_points // 2, 2):
        return None
    if best_mask.sum() < min_inlier_ratio * n:
        return None
    a, b = _lstsq(d[best_mask], inv_z[best_mask], None if w is None else w[best_mask])
    if a <= 0:
        # Inlier dồn vào một cụm cùng độ sâu (vd. mặt thùng chắn khung) ⇒ bình phương tối thiểu suy biến;
        # giữ mô hình RANSAC tốt nhất (đã được chính các inlier này xác nhận) thay vì bỏ khung.
        a = best_ab[0]
        b = float(np.median(inv_z[best_mask] - a * d[best_mask]))  # chỉnh lại độ lệch trên toàn bộ inlier
    fit = ScaleFit(a, b, 0.0, int(best_mask.sum()), int(n))
    zp = fit.depth(d[best_mask])
    rms = float(np.sqrt(np.nanmean(((zp - z[best_mask]) / z[best_mask]) ** 2)))
    return ScaleFit(a, b, rms, int(best_mask.sum()), int(n))


def pixel_rays(us: np.ndarray, vs: np.ndarray, K: np.ndarray) -> np.ndarray:
    """Tia quang học (Nx3, z = 1) cho các pixel ảnh gốc (không méo)."""
    fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
    us = np.asarray(us, dtype=np.float64).ravel()
    vs = np.asarray(vs, dtype=np.float64).ravel()
    return np.column_stack(((us - cx) / fx, (vs - cy) / fy, np.ones_like(us)))


def floor_depth(us: np.ndarray, vs: np.ndarray, K: np.ndarray, T_base_opt: np.ndarray,
                floor_z: float = 0.0) -> np.ndarray:
    """Độ sâu quang học Z mà pixel sẽ có NẾU nó nằm trên sàn phẳng z_base = floor_z.

    NaN cho pixel nhìn lên trên đường chân trời (không cắt sàn).
    """
    rays = pixel_rays(us, vs, K)
    R, c = T_base_opt[:3, :3], T_base_opt[:3, 3]
    dz = rays @ R[2, :]               # thành phần z_base của tia (ứng với Z_opt = 1)
    with np.errstate(divide="ignore", invalid="ignore"):
        t = (floor_z - c[2]) / dz
    return np.where((dz < -1e-6) & (t > 0), t, np.nan)


def apply_range_offset(points_laser: np.ndarray, offset_m: float) -> np.ndarray:
    """Cộng ``offset_m`` vào khoảng cách mỗi điểm laser, giữ nguyên hướng tia (bù bias LiDAR).

    Đo 2026-11-15: C1 đọc thiếu ~1.4 cm so với thước ở 0.3–0.8 m ⇒ offset +0.014. Điểm ở gốc giữ nguyên.
    """
    pts = np.asarray(points_laser, dtype=np.float64).reshape((-1, 3))
    if offset_m == 0.0 or pts.shape[0] == 0:
        return pts
    r = np.linalg.norm(pts[:, :2], axis=1)
    scale = np.where(r > 1e-9, (r + offset_m) / np.maximum(r, 1e-9), 1.0)
    out = pts.copy()
    out[:, :2] *= scale[:, None]
    return out


def lidar_anchors(points_laser: np.ndarray, T_opt_laser: np.ndarray, K: np.ndarray,
                  width: int, height: int) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Chiếu điểm laser vào ảnh (không méo) → (u, v, Z quang học) cho điểm nằm trong ảnh."""
    pts = np.asarray(points_laser, dtype=np.float64).reshape((-1, 3))
    opt = (T_opt_laser[:3, :3] @ pts.T + T_opt_laser[:3, 3:4]).T
    front = opt[:, 2] > 0.05
    opt = opt[front]
    u = K[0, 0] * opt[:, 0] / opt[:, 2] + K[0, 2]
    v = K[1, 1] * opt[:, 1] / opt[:, 2] + K[1, 2]
    inside = (u >= 0) & (u < width) & (v >= 0) & (v < height)
    return u[inside], v[inside], opt[inside, 2]


def sample_map(depth_map: np.ndarray, us: np.ndarray, vs: np.ndarray, image_w: int, image_h: int,
               window: int = 1) -> np.ndarray:
    """Lấy giá trị bản đồ độ sâu (độ phân giải model) tại pixel ảnh gốc, median cửa sổ (2w+1)²."""
    h, w = depth_map.shape
    cols = np.clip(np.round((np.asarray(us) + 0.5) * w / image_w - 0.5).astype(int), 0, w - 1)
    rows = np.clip(np.round((np.asarray(vs) + 0.5) * h / image_h - 0.5).astype(int), 0, h - 1)
    if window <= 0:
        return depth_map[rows, cols].astype(np.float64)
    out = np.empty(cols.size, dtype=np.float64)
    for k, (r, c) in enumerate(zip(rows, cols)):
        patch = depth_map[max(0, r - window):r + window + 1, max(0, c - window):c + window + 1]
        out[k] = float(np.median(patch))
    return out


def depth_spread(z: np.ndarray) -> float:
    """Độ trải (p90-p10)/median của 1/Z — nhỏ nghĩa là mọi điểm LiDAR cùng một khoảng cách."""
    z = np.asarray(z, dtype=np.float64)
    z = z[np.isfinite(z) & (z > 0)]
    if z.size < 2:
        return 0.0
    inv = 1.0 / z
    return float((np.percentile(inv, 90) - np.percentile(inv, 10)) / np.median(inv))


def fit_offset_only(d: np.ndarray, z: np.ndarray, prior: ScaleFit, min_points: int = 12,
                    inlier_tol_rel: float = 0.08) -> Optional[ScaleFit]:
    """Giữ hệ số a của khung tốt trước, chỉ tính lại b (khi cảnh không đủ độ sâu để fit 2 tham số)."""
    d = np.asarray(d, dtype=np.float64).ravel()
    z = np.asarray(z, dtype=np.float64).ravel()
    ok = np.isfinite(d) & np.isfinite(z) & (z > 0.05)
    d, z = d[ok], z[ok]
    if d.size < min_points:
        return None
    b = float(np.median(1.0 / z - prior.a * d))
    fit = ScaleFit(prior.a, b, 0.0, 0, int(d.size))
    zp = fit.depth(d)
    rel = np.abs(zp - z) / z
    inl = rel < inlier_tol_rel
    if inl.sum() < 0.5 * d.size:
        return None
    return ScaleFit(prior.a, b, float(np.sqrt(np.nanmean(rel[inl] ** 2))), int(inl.sum()), int(d.size))


def fit_frame(depth_map: np.ndarray, lidar_u: np.ndarray, lidar_v: np.ndarray, lidar_z: np.ndarray,
              K: np.ndarray, T_base_opt: np.ndarray, image_w: int, image_h: int, *,
              use_floor: bool = True, floor_rows: int = 6, floor_cols: int = 16,
              floor_tol_m: float = 0.04, floor_weight: float = 0.5,
              prior: Optional[ScaleFit] = None, min_spread: float = 0.15, **ransac) -> Optional[ScaleFit]:
    """Fit cho một khung: LiDAR trước, rồi (tuỳ chọn) thêm điểm sàn để ổn định thang đo xa mặt quét.

    Điểm sàn chỉ được nhận nếu, theo fit LiDAR ban đầu, chúng đã nằm gần mặt sàn (±floor_tol_m)
    — tránh coi chân bàn/thùng là sàn.
    Cảnh "phẳng" (mọi điểm LiDAR gần cùng khoảng cách, độ trải < min_spread): 2 tham số không xác định
    được ⇒ dùng ``prior`` (khung tốt trước) và chỉ fit lại độ lệch; không có prior ⇒ None.
    """
    d_lidar = sample_map(depth_map, lidar_u, lidar_v, image_w, image_h, window=1)
    if depth_spread(lidar_z) < min_spread:
        if prior is None:
            return None
        return fit_offset_only(d_lidar, lidar_z, prior,
                               min_points=int(ransac.get("min_points", 12)),
                               inlier_tol_rel=float(ransac.get("inlier_tol_rel", 0.08)))
    fit = fit_inverse_depth(d_lidar, lidar_z, **ransac)
    if fit is None or not use_floor:
        return fit
    # Lưới pixel ở nửa dưới ảnh (dưới chân trời) làm ứng viên sàn.
    vs = np.linspace(image_h * 0.62, image_h - 4, floor_rows)
    us = np.linspace(8, image_w - 8, floor_cols)
    uu, vv = np.meshgrid(us, vs)
    uu, vv = uu.ravel(), vv.ravel()
    z_floor = floor_depth(uu, vv, K, T_base_opt)
    d_floor = sample_map(depth_map, uu, vv, image_w, image_h, window=1)
    z_fit = fit.depth(d_floor)
    rays = pixel_rays(uu, vv, K)
    pts_base = (T_base_opt[:3, :3] @ (rays * z_fit[:, None]).T).T + T_base_opt[:3, 3]
    is_floor = np.isfinite(z_floor) & np.isfinite(z_fit) & (np.abs(pts_base[:, 2]) < floor_tol_m)
    if is_floor.sum() < 4:
        return fit
    d_all = np.concatenate((d_lidar, d_floor[is_floor]))
    z_all = np.concatenate((lidar_z, z_floor[is_floor]))
    w_all = np.concatenate((np.ones_like(lidar_z), np.full(int(is_floor.sum()), floor_weight)))
    refined = fit_inverse_depth(d_all, z_all, weights=w_all, **ransac)
    return refined or fit


# ----------------------------------------------------------------------------- bù lệch theo hàng ảnh
@dataclass(frozen=True)
class RowGain:
    """Hệ số nhân độ sâu theo hàng ảnh ``g(ny)``, ny = (v − cy)/fy (ADR-020).

    Depth Anything có lệch phụ thuộc hàng (đo 2026-11-15: mặt thùng ĐỨNG cho phần dưới gần hơn ~4 cm ở 75 cm).
    LiDAR 2D chỉ neo được một hàng nên fit affine không bù được; bảng này hiệu chuẩn một lần trên mặt phẳng
    đứng bằng ``scripts/calibrate_depth_rows.py``. Ngoài dải đã đo thì giữ giá trị biên (không ngoại suy).
    """
    ny: tuple
    gain: tuple

    def __call__(self, vs: np.ndarray, cy: float, fy: float) -> np.ndarray:
        ny = (np.asarray(vs, dtype=np.float64) - cy) / fy
        return np.interp(ny, np.asarray(self.ny), np.asarray(self.gain))

    def normalized_at(self, ny0: float) -> "RowGain":
        g0 = float(np.interp(ny0, np.asarray(self.ny), np.asarray(self.gain)))
        return RowGain(tuple(self.ny), tuple(float(g) / g0 for g in self.gain))

    def to_dict(self) -> dict:
        return {"ny": [round(float(v), 5) for v in self.ny], "gain": [round(float(g), 5) for g in self.gain]}

    @staticmethod
    def from_dict(data: dict) -> Optional["RowGain"]:
        ny, gain = data.get("ny"), data.get("gain")
        if not ny or not gain or len(ny) != len(gain) or len(ny) < 2:
            return None
        order = np.argsort(np.asarray(ny, dtype=np.float64))
        ny_a = np.asarray(ny, dtype=np.float64)[order]
        g_a = np.asarray(gain, dtype=np.float64)[order]
        if not (np.isfinite(ny_a).all() and np.isfinite(g_a).all()) or (g_a <= 0.5).any() or (g_a >= 1.5).any():
            return None
        return RowGain(tuple(ny_a), tuple(g_a))


def estimate_row_gain(ny_samples: np.ndarray, ratio_samples: np.ndarray, bins: np.ndarray,
                      anchor_ny: float, min_per_bin: int = 3) -> Optional[RowGain]:
    """Gộp các mẫu tỉ số (đúng/ước lượng) theo dải ny (median), làm mượt 3 điểm, chuẩn hoá g = 1 tại hàng neo."""
    ny_samples = np.asarray(ny_samples, dtype=np.float64)
    ratio_samples = np.asarray(ratio_samples, dtype=np.float64)
    centers, gains = [], []
    for lo, hi in zip(bins[:-1], bins[1:]):
        sel = (ny_samples >= lo) & (ny_samples < hi) & np.isfinite(ratio_samples)
        if sel.sum() >= min_per_bin:
            centers.append(0.5 * (lo + hi))
            gains.append(float(np.median(ratio_samples[sel])))
    if len(centers) < 2:
        return None
    g = np.asarray(gains)
    if len(g) >= 3:
        g = np.concatenate(([g[0]], np.convolve(g, np.ones(3) / 3.0, mode="valid"), [g[-1]]))
    return RowGain(tuple(centers), tuple(g)).normalized_at(anchor_ny)


# ----------------------------------------------------------------------------- mô hình METRIC (ADR-033)
@dataclass(frozen=True)
class MetricScaleFit:
    """Depth Anything V2 Metric-Indoor xuất độ sâu MÉT (gần đúng) ⇒ LiDAR chỉ sửa MỘT hệ số thang ``Z = s·D``.

    Cùng giao diện với ``ScaleFit`` (``depth``, ``a``, ``rms_rel``, ``inliers``, ``anchors``) để cloud_builder dùng chung.
    """
    s: float
    rms_rel: float
    inliers: int
    anchors: int

    @property
    def a(self) -> float:            # cho code ghi trạng thái cũ
        return self.s

    def depth(self, d: np.ndarray) -> np.ndarray:
        z = np.asarray(d, dtype=np.float64) * self.s
        return np.where(z > 1e-3, z, np.nan)


def fit_metric_scale(d_metric: np.ndarray, z_lidar: np.ndarray, min_points: int = 6,
                     inlier_tol_rel: float = 0.08) -> Optional[MetricScaleFit]:
    """Hệ số thang trung vị z_lidar / d_metric, loại ngoại lai (> tol quanh trung vị) rồi lấy lại trung vị."""
    d = np.asarray(d_metric, dtype=np.float64).ravel()
    z = np.asarray(z_lidar, dtype=np.float64).ravel()
    ok = np.isfinite(d) & np.isfinite(z) & (d > 0.05) & (z > 0.05)
    d, z = d[ok], z[ok]
    if d.size < min_points:
        return None
    ratio = z / d
    s0 = float(np.median(ratio))
    inl = np.abs(ratio / s0 - 1.0) < inlier_tol_rel
    if inl.sum() < max(min_points // 2, 3):
        return None
    s = float(np.median(ratio[inl]))
    rel = np.abs(d[inl] * s - z[inl]) / z[inl]
    return MetricScaleFit(s, float(np.sqrt(np.mean(rel ** 2))), int(inl.sum()), int(d.size))


class ScaleEma:
    """Làm mượt hệ số thang ``s`` của mô hình METRIC qua các khung (log-EMA), loại bước nhảy > ``max_jump``.

    KHÔNG dùng cho mô hình tương đối: (a, b) của Depth Anything tương đối đổi hợp lệ theo từng ảnh (chuẩn hoá theo ảnh) ⇒
    làm mượt sẽ sai. Mô hình metric có thang gần như cố định ⇒ EMA giữ đám mây ổn định, và khi không có điểm neo LiDAR
    (cảnh "phẳng", thùng đen hấp thụ laser…) vẫn có thang gần nhất để dùng.
    """

    def __init__(self, alpha: float = 0.3, max_jump: float = 0.15, max_age_s: float = 300.0):
        self.alpha, self.max_jump, self.max_age_s = alpha, max_jump, max_age_s
        self.s: Optional[float] = None
        self.t = -1e9
        self.rejected = 0

    def update(self, fit: Optional[MetricScaleFit], now: float) -> Optional[float]:
        if fit is not None:
            if self.s is None or now - self.t > self.max_age_s:
                self.s = fit.s
            elif abs(fit.s / self.s - 1.0) > self.max_jump:
                self.rejected += 1
                if self.rejected >= 3:            # thang thật đã đổi (vd. đổi cảnh) ⇒ chấp nhận sau 3 lần liên tiếp
                    self.s, self.rejected = fit.s, 0
            else:
                self.s = float(np.exp((1 - self.alpha) * np.log(self.s) + self.alpha * np.log(fit.s)))
                self.rejected = 0
            self.t = now
        return self.s if self.s is not None and now - self.t <= self.max_age_s else None


def edge_mask(z_map: np.ndarray, rel_thresh: float = 0.06, dilate: int = 1) -> np.ndarray:
    """Pixel "bay" ở biên vật: nơi độ sâu nhảy tương đối |∇Z|/Z > ``rel_thresh`` giữa hai pixel kề (độ phân giải model).

    Depth đơn ảnh nội suy mượt qua biên vật ⇒ điểm 3D nằm lơ lửng giữa vật trước và nền sau ("kéo giãn biên"). Bỏ chúng
    giúp Nav2/OctoMap không thấy vật cản ma.
    """
    z = np.asarray(z_map, dtype=np.float64)
    zz = np.where(np.isfinite(z) & (z > 0), z, np.nan)
    gx = np.abs(np.diff(zz, axis=1, append=zz[:, -1:]))
    gy = np.abs(np.diff(zz, axis=0, append=zz[-1:, :]))
    rel = np.fmax(gx, gy) / zz
    mask = ~(rel <= rel_thresh)                      # NaN ⇒ bỏ luôn
    if dilate > 0:
        import cv2
        mask = cv2.dilate(mask.astype(np.uint8), np.ones((2 * dilate + 1, 2 * dilate + 1), np.uint8)) > 0
    return mask
