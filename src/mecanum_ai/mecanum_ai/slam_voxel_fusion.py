"""ADR-079/080: gộp vật cản 3D camera+LiDAR vào bản đồ SLAM khi lưu.

Module thuần numpy (không ROS, dễ test): chiếu điểm depth có độ cao nằm trong
dải cấu hình xuống **voxel grid 3D** trên lưới đang có của ``/map``, dùng lại
bộ log-odds/xác nhận của ``MapChangeFilter`` (ADR-048) nhưng **không** làm
costmap và không thay TF.

ADR-080: grid 3D (`z_resolution × z_voxels`) giữ đúng chiều cao của vật; chiếu
2D là cột có ít nhất một voxel xác nhận, và cloud ra cho Nav2 VoxelLayer global
là tâm voxel thật (z theo bin), không phải chiều cao cố định.

Khác ADR-048: bằng chứng không tự decay trong phiên lập bản đồ (``decay=0``),
và ô có người (từ ``/scene``) bị loại vĩnh viễn khỏi bản đồ lưu. Kết quả là một
OccupancyGrid đầy đủ (map gốc + ô mới xác nhận), phục vụ lệnh map_saver_cli
ghi ra ``<map>_voxel.yaml/.pgm`` — không ghi đè map gốc.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from .map_change import ChangeParams, MapChangeFilter, scan_points_xy, transform_xy


@dataclass(frozen=True)
class SlamVoxelParams:
    z_min_m: float = 0.08          # thấp hơn mặt quét LiDAR: hộp, chân bàn
    z_max_m: float = 0.60          # dải đang dùng cho vật cản thấp ở ADR-048
    z_resolution_m: float = 0.05   # ADR-080: cao 1 bin voxel
    z_voxels: int = 12             # 12 × 0.05 = 0.60 m, khớp VoxelLayer global
    origin_z_m: float = 0.0
    lidar_z_m: float = 0.20        # mặt quét C1 ~0.20 m ⇒ clear/xác nhận bin này
    voxel_confirm_m: float = 0.8   # ngưỡng 1 voxel (đã gating bằng confirmed() 2D)
    person_radius_m: float = 0.35  # ô quanh người bị chặn, không bake vào map
    # ADR-079: trong phiên lập bản đồ bằng chứng không tự mất (khác ADR-048/MapChangeFilter).
    change: ChangeParams = field(default_factory=lambda: ChangeParams(decay=0.0))


def cloud_xyz(msg) -> np.ndarray:
    """PointCloud2 → Nx3 float64; trả mảng rỗng nếu payload hỏng."""
    step = max(3, int(msg.point_step) // 4)
    try:
        raw = np.frombuffer(bytes(msg.data), dtype=np.float32).reshape(-1, step)[:, :3]
        return raw.astype(np.float64)
    except (ValueError, TypeError):  # pragma: no cover - payload lỗi hiếm
        return np.zeros((0, 3))


def grid_key(width: int, height: int, resolution: float, origin_xy) -> tuple:
    """Khoá nhận diện cùng một lưới map (SLAM cập nhật dữ liệu nhưng không đổi khung)."""
    return (int(width), int(height), round(float(resolution), 4),
            round(float(origin_xy[0]), 3), round(float(origin_xy[1]), 3))


class SlamVoxelFusion:
    def __init__(self, map_data, width: int, height: int, resolution: float,
                 origin_xy, params: SlamVoxelParams | None = None):
        self.p = params or SlamVoxelParams()
        self.w, self.h, self.res = int(width), int(height), float(resolution)
        self.ox, self.oy = float(origin_xy[0]), float(origin_xy[1])
        self.key = grid_key(self.w, self.h, self.res, (self.ox, self.oy))
        self.base = np.asarray(map_data, dtype=np.int8).reshape(self.h, self.w).copy()
        self.blocked = np.zeros((self.h, self.w), dtype=bool)
        self.filter = MapChangeFilter(
            self.base, self.w, self.h, self.res, (self.ox, self.oy), self.p.change
        )
        self.nz = max(1, int(self.p.z_voxels))
        self.voxels = np.zeros((self.nz, self.h, self.w), dtype=np.float32)

    # --------------------------------------------------------------- toạ độ z
    def _bin(self, z) -> np.ndarray:
        raw = np.floor((np.asarray(z, dtype=np.float64) - self.p.origin_z_m)
                       / max(1e-6, self.p.z_resolution_m)).astype(np.int64)
        return np.clip(raw, 0, self.nz - 1)

    @property
    def lidar_bin(self) -> int:
        return int(self._bin([self.p.lidar_z_m])[0])

    # ------------------------------------------------------------------ map
    def update_map(self, map_data, width: int, height: int, resolution: float, origin_xy) -> None:
        """SLAM phát map mới liên tục: giữ bằng chứng nếu cùng khung, reset nếu đổi khung."""
        key = grid_key(width, height, resolution, origin_xy)
        fresh = np.asarray(map_data, dtype=np.int8).reshape(self.h if key == self.key else int(height),
                                                             self.w if key == self.key else int(width)).copy()
        replacement = MapChangeFilter(
            fresh, int(width), int(height), float(resolution), (float(origin_xy[0]), float(origin_xy[1])),
            self.p.change,
        )
        if key == self.key:
            replacement.lidar = self.filter.lidar
            replacement.camera = self.filter.camera
            replacement.localized_ok = self.filter.localized_ok
            replacement.last_match = self.filter.last_match
        else:
            self.w, self.h, self.res = int(width), int(height), float(resolution)
            self.ox, self.oy = float(origin_xy[0]), float(origin_xy[1])
            self.blocked = np.zeros((self.h, self.w), dtype=bool)
            self.voxels = np.zeros((self.nz, self.h, self.w), dtype=np.float32)
        self.key = key
        self.base = fresh
        self.filter = replacement

    # --------------------------------------------------------------- cảm biến
    def add_scan(self, ranges, angle_min: float, angle_increment: float,
                 range_min: float, range_max: float, T_map_laser: np.ndarray) -> bool:
        origin, points = scan_points_xy(
            ranges, angle_min, angle_increment, range_min, range_max,
            T_map_laser, self.p.change.max_range_m,
        )
        ok = self.filter.add_lidar(origin, points)
        if ok:
            # LiDAR chỉ clear/xác nhận bin mặt quét; bin thấp hơn (vật ADR-048) không bị xoá.
            layer = self.voxels[self.lidar_bin]
            self.filter._rays_clear(layer, origin, points)
            self.filter._hit(layer, points, self.p.change.w_lidar)
        return ok

    def add_cloud(self, points_xyz, T_map_cloud: np.ndarray, camera_xy=None, scale: float = 1.0) -> None:
        """Điểm camera+LiDAR có z trong dải → voxel 3D; xy vẫn qua MapChangeFilter."""
        cloud = np.asarray(points_xyz, dtype=np.float64).reshape(-1, 3)
        if cloud.size == 0:
            return
        finite = np.isfinite(cloud).all(axis=1)
        valid = finite & (cloud[:, 2] >= self.p.z_min_m) & (cloud[:, 2] <= self.p.z_max_m)
        if not valid.any():
            return
        pts = cloud[valid]
        xy = transform_xy(pts, T_map_cloud)
        origin = np.asarray(camera_xy if camera_xy is not None else T_map_cloud[:2, 3], dtype=np.float64).reshape(2)
        self.filter.add_depth(origin, xy, scale=scale)
        r, c = self.filter.cells(xy)
        if r.size == 0:
            return
        k = self._bin(pts[:, 2])
        keep = self.filter.allowed[r, c] & ~self.blocked[r, c]
        if not keep.any():
            return
        inc = float(self.p.change.w_depth) * max(0.0, min(1.0, float(scale)))
        idx = (k[keep], r[keep], c[keep])
        self.voxels[idx] = np.minimum(self.voxels[idx] + inc, self.p.change.max_lo)

    # ------------------------------------------------------------------- mask
    def clear_person_mask(self) -> None:
        self.blocked[:] = False

    def mask_person(self, xy_map) -> None:
        """Người động không được bake vào map: chặn ô quanh vị trí người ở MỌI bin z."""
        radius = max(1, int(np.ceil(self.p.person_radius_m / self.res)))
        r, c = self.filter.cells(xy_map)
        for rr, cc in zip(r, c):
            r0, r1 = max(0, rr - radius), min(self.h, rr + radius + 1)
            c0, c1 = max(0, cc - radius), min(self.w, cc + radius + 1)
            self.blocked[r0:r1, c0:c1] = True
            self.filter.lidar[r0:r1, c0:c1] = np.minimum(self.filter.lidar[r0:r1, c0:c1], 0.0)
            self.filter.camera[r0:r1, c0:c1] = np.minimum(self.filter.camera[r0:r1, c0:c1], 0.0)
            self.voxels[:, r0:r1, c0:c1] = np.minimum(self.voxels[:, r0:r1, c0:c1], 0.0)

    # ---------------------------------------------------------------- kết quả
    def confirmed(self) -> np.ndarray:
        """Xy đã xác nhận (LiDAR cùng thấy hoặc camera ≥ 3 khung), không có người."""
        return self.filter.confirmed() & ~self.blocked

    def voxel_confirmed(self) -> np.ndarray:
        """Mask 3D: bin có đủ bằng chứng VÀ cột xy đã xác nhận."""
        mask = self.voxels >= float(self.p.voxel_confirm_m)
        mask &= ~self.blocked[None, :, :]
        mask &= self.filter.allowed[None, :, :]
        mask &= self.confirmed()[None, :, :]
        return mask

    def projected_2d(self) -> np.ndarray:
        """Chiếu 2D: ô xác nhận có ít nhất một voxel — giữ đúng footprint x/y."""
        return self.confirmed() & (np.max(self.voxels, axis=0) > 0.0)

    def cloud_points_map(self) -> np.ndarray:
        """Tâm voxel xác nhận, frame map, Nx3; z theo bin thật (ADR-080)."""
        k, r, c = np.nonzero(self.voxel_confirmed())
        if k.size == 0:
            return np.zeros((0, 3))
        x = self.ox + (c + 0.5) * self.res
        y = self.oy + (r + 0.5) * self.res
        z = self.p.origin_z_m + (k + 0.5) * self.p.z_resolution_m
        return np.column_stack((x, y, z))

    def fused_data(self) -> np.ndarray:
        """OccupancyGrid data: map gốc giữ nguyên, ô mới xác nhận thành 100."""
        fused = self.base.copy()
        fused[self.projected_2d()] = 100
        return fused.astype(np.int8)

    def stats(self) -> dict:
        conf = self.confirmed()
        vox = self.voxel_confirmed()
        return {
            "added_cells": int(np.count_nonzero(conf)),
            "blocked_cells": int(np.count_nonzero(self.blocked)),
            "voxel_cells": int(np.count_nonzero(vox)),
            "cloud_points": int(np.count_nonzero(vox)),
            "localized_ok": bool(self.filter.localized_ok),
            "map_match": round(float(self.filter.last_match), 2),
        }
