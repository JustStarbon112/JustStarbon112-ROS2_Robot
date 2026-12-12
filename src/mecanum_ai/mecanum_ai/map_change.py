"""ADR-048: "con mắt" đối chiếu BẢN ĐỒ — xác nhận vật cản MỚI (không có trong map đã lưu) bằng nhiều cảm biến.

Giống EKF gộp odometry bánh + IMU: mỗi cảm biến cho một bằng chứng có trọng số; chỉ khi bằng chứng cộng lại đủ lớn mới tin là vật mới.
Hoàn toàn thuần numpy (test được, không ROS). Lưới căn đúng ``/map`` (cùng độ phân giải, gốc).

Hai lưới log-odds riêng:
- ``lidar``: điểm LiDAR rơi vào ô TRỐNG của map ⇒ cộng; tia LiDAR đi qua ô ⇒ trừ (vật đi khỏi ⇒ xoá).
- ``camera``: điểm depth 3D camera (phía trước) + vật YOLO ⇒ cộng; tia từ camera tới điểm depth ⇒ trừ. LiDAR KHÔNG xoá lưới camera (vật thấp dưới
  mặt quét LiDAR — hộp, chân bàn — LiDAR không thấy nên không được phép xoá).
Tổng = lidar + camera ≥ ``confirm`` ⇒ vật mới XÁC NHẬN. Ô thuộc tường map (giãn ``wall_margin`` ô — dung sai định vị) hoặc ngoài map (chưa biết) ⇒ bỏ.
Ví dụ với trọng số mặc định: LiDAR 2 lần quét, hoặc LiDAR + camera cùng thấy, hoặc camera ≥ 3 khung ⇒ xác nhận; 1 khung camera / YOLO nhiễu ⇒ không.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

try:
    import cv2
except ImportError:  # pragma: no cover — cv2 có sẵn trong dự án
    cv2 = None


def _clamp_scale(value: float) -> float:
    """Giới hạn trọng số camera/YOLO trong [0, 1]; NaN/lỗi ⇒ 1 (giữ hành vi cũ)."""
    try:
        number = float(value)
    except (TypeError, ValueError):
        return 1.0
    if number != number:
        return 1.0
    return max(0.0, min(1.0, number))


@dataclass(frozen=True)
class ChangeParams:
    w_lidar: float = 0.9
    w_depth: float = 0.7
    w_yolo: float = 0.6
    clear: float = 0.35          # mỗi lần tia đi qua ô
    confirm: float = 1.5
    max_lo: float = 4.0
    min_lo: float = -2.0
    wall_margin: int = 2         # ô (0.05 m ⇒ 10 cm) quanh tường map coi là "map cũ"
    max_range_m: float = 4.0
    min_match: float = 0.6       # ADR-050: ≥ 60 % điểm LiDAR phải trùng tường map (±2 ô) mới tin định vị ⇒ mới học vật mới
    decay: float = 0.01          # ADR-050: bằng chứng dương tự giảm mỗi chu kỳ publish 0.2 s (vật khuất ~60 s ⇒ tự mất)


class MapChangeFilter:
    def __init__(self, map_data, width: int, height: int, resolution: float, origin_xy: tuple,
                 params: ChangeParams = ChangeParams()):
        self.w, self.h, self.res = int(width), int(height), float(resolution)
        self.ox, self.oy = float(origin_xy[0]), float(origin_xy[1])
        self.p = params
        grid = np.asarray(map_data, dtype=np.int16).reshape(self.h, self.w)
        wall = (grid >= 65).astype(np.uint8)
        if params.wall_margin > 0 and cv2 is not None:
            k = 2 * params.wall_margin + 1
            wall = cv2.dilate(wall, np.ones((k, k), np.uint8))
        # chỉ xét ô TRỐNG đã biết, cách tường map > margin
        self.allowed = (grid >= 0) & (grid < 65) & (wall == 0)
        self.wall_zone = wall > 0
        self.has_walls = bool(self.wall_zone.any())
        self.localized_ok = True
        self.last_match = 1.0
        self.lidar = np.zeros((self.h, self.w), np.float32)
        self.camera = np.zeros((self.h, self.w), np.float32)

    # ---------------------------------------------------------------- toạ độ
    def cells(self, xy) -> tuple:
        xy = np.asarray(xy, dtype=np.float64).reshape(-1, 2)
        c = np.floor((xy[:, 0] - self.ox) / self.res).astype(np.int64)
        r = np.floor((xy[:, 1] - self.oy) / self.res).astype(np.int64)
        ok = (c >= 0) & (c < self.w) & (r >= 0) & (r < self.h)
        return r[ok], c[ok]

    def _unique(self, r, c):
        if r.size == 0:
            return r, c
        idx = np.unique(r * self.w + c)
        return idx // self.w, idx % self.w

    def _hit(self, grid, xy, weight):
        r, c = self._unique(*self.cells(xy))
        keep = self.allowed[r, c]
        grid[r[keep], c[keep]] = np.minimum(grid[r[keep], c[keep]] + weight, self.p.max_lo)

    def _rays_clear(self, grid, origin_xy, ends_xy, hit_cells_xy=None, scale: float = 1.0):
        """Trừ chứng cứ các ô tia đi QUA (bỏ ô cuối = chỗ có vật)."""
        ends = np.asarray(ends_xy, dtype=np.float64).reshape(-1, 2)
        if ends.size == 0:
            return
        o = np.asarray(origin_xy, dtype=np.float64).reshape(1, 2)
        vec = ends - o
        dist = np.hypot(vec[:, 0], vec[:, 1])
        step = self.res * 0.5
        n = int(min(self.p.max_range_m, float(dist.max(initial=0.0))) / step)
        if n <= 1:
            return
        t = np.arange(1, n) * step                                   # bỏ điểm gốc
        frac = t[None, :] / np.maximum(dist[:, None], 1e-6)
        inside = frac < (1.0 - (self.res * 1.5) / np.maximum(dist[:, None], 1e-6))   # dừng trước ô có vật ~1.5 ô
        pts = o[:, None, :] + vec[:, None, :] * frac[..., None]
        pts = pts[inside]
        r, c = self._unique(*self.cells(pts))
        grid[r, c] = np.maximum(grid[r, c] - self.p.clear * _clamp_scale(scale), self.p.min_lo)

    # ---------------------------------------------------------------- cảm biến
    def match_ratio(self, points_xy) -> float:
        """Tỉ lệ điểm scan rơi vào vùng tường map (giãn margin) — đo định vị có khớp map không."""
        r, c = self.cells(points_xy)
        if r.size < 20 or not self.has_walls:
            return 1.0
        return float(self.wall_zone[r, c].mean())

    def add_lidar(self, sensor_xy, points_xy) -> bool:
        """ADR-050: scan không khớp map (AMCL lệch) ⇒ KHÔNG học: điểm lệch sẽ bị coi nhầm là vật mới khắp phòng."""
        self.last_match = self.match_ratio(points_xy)
        self.localized_ok = self.last_match >= self.p.min_match
        if not self.localized_ok:
            return False
        self._rays_clear(self.lidar, sensor_xy, points_xy)
        self._hit(self.lidar, points_xy, self.p.w_lidar)
        return True

    def add_depth(self, camera_xy, points_xy, scale: float = 1.0):
        if not self.localized_ok:
            return
        self._rays_clear(self.camera, camera_xy, points_xy, scale=scale)
        self._hit(self.camera, points_xy, self.p.w_depth * _clamp_scale(scale))

    def add_yolo(self, points_xy, scale: float = 1.0):
        if not self.localized_ok:
            return
        self._hit(self.camera, points_xy, self.p.w_yolo * _clamp_scale(scale))

    def decay_step(self):
        for g in (self.lidar, self.camera):
            pos = g > 0
            g[pos] = np.maximum(g[pos] - self.p.decay, 0.0)

    def reset_evidence(self):
        self.lidar[:] = 0.0
        self.camera[:] = 0.0

    # ---------------------------------------------------------------- kết quả
    def confirmed(self) -> np.ndarray:
        # Mỗi nguồn chỉ góp phần DƯƠNG: bằng chứng "trống" của LiDAR (tia bay qua phía trên vật thấp) không được phủ quyết vật camera thấy.
        evidence = np.maximum(self.lidar, 0.0) + np.maximum(self.camera, 0.0)
        return (evidence >= self.p.confirm) & self.allowed

    def sources_at(self, r: int, c: int) -> list:
        out = []
        if self.lidar[r, c] > 0.3:
            out.append("LiDAR")
        if self.camera[r, c] > 0.3:
            out.append("camera")
        return out

    def grid_values(self) -> np.ndarray:
        """OccupancyGrid data (int8): 100 = vật mới xác nhận, 0 = còn lại (StaticLayer use_maximum ⇒ giữ tường map gốc)."""
        return np.where(self.confirmed(), 100, 0).astype(np.int8)

    def path_status(self, plan_xy, robot_xy, lookahead_m: float = 3.0, radius_m: float = 0.20) -> dict:
        """Lộ trình Nav2 trong ``lookahead_m`` phía trước có bị vật MỚI chặn không (cách thân lộ trình ≤ ``radius_m``)."""
        plan = np.asarray(plan_xy, dtype=np.float64).reshape(-1, 2)
        if plan.shape[0] == 0:
            return {"has_plan": False, "clear": True}
        if not self.localized_ok:
            return {"has_plan": True, "clear": True, "localized_ok": False}
        conf = self.confirmed()
        if not conf.any():
            return {"has_plan": True, "clear": True}
        rr, cc = np.nonzero(conf)
        obs = np.column_stack([self.ox + (cc + 0.5) * self.res, self.oy + (rr + 0.5) * self.res])
        start = int(np.argmin(np.hypot(plan[:, 0] - robot_xy[0], plan[:, 1] - robot_xy[1])))
        travelled = 0.0
        for i in range(start, plan.shape[0]):
            if i > start:
                travelled += float(np.hypot(*(plan[i] - plan[i - 1])))
            if travelled > lookahead_m:
                break
            d = np.hypot(obs[:, 0] - plan[i, 0], obs[:, 1] - plan[i, 1])
            j = int(np.argmin(d))
            if d[j] <= radius_m:
                return {"has_plan": True, "clear": False, "blocked_at_m": round(travelled, 2),
                        "x": round(float(obs[j, 0]), 2), "y": round(float(obs[j, 1]), 2),
                        "sources": self.sources_at(int(rr[j]), int(cc[j]))}
        return {"has_plan": True, "clear": True}


def scan_points_xy(ranges, angle_min: float, angle_increment: float, range_min: float, range_max: float,
                   T_map_laser: np.ndarray, max_range_m: float = 4.0):
    """LaserScan ⇒ (gốc laser trong map, điểm map Nx2) — bỏ inf/ngoài tầm."""
    r = np.asarray(ranges, dtype=np.float64)
    a = angle_min + np.arange(r.size) * angle_increment
    ok = np.isfinite(r) & (r >= max(range_min, 0.05)) & (r <= min(range_max, max_range_m))
    pts = np.column_stack([r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok]), np.zeros(ok.sum()), np.ones(ok.sum())])
    world = (T_map_laser @ pts.T).T[:, :2]
    return T_map_laser[:2, 3].copy(), world


def transform_xy(points_xyz, T: np.ndarray):
    p = np.asarray(points_xyz, dtype=np.float64).reshape(-1, 3)
    if p.size == 0:
        return np.zeros((0, 2))
    return (T[:3, :3] @ p.T).T[:, :2] + T[:2, 3]


def yaw_matrix(x: float, y: float, z: float, qx: float, qy: float, qz: float, qw: float) -> np.ndarray:
    """Quaternion + tịnh tiến ⇒ 4×4."""
    n = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw) or 1.0
    qx, qy, qz, qw = qx / n, qy / n, qz / n, qw / n
    R = np.array([[1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
                  [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
                  [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)]])
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = (x, y, z)
    return T
