"""Biến đổi camera_optical_frame ↔ base_link ↔ laser, tái dùng hàm hiệu chuẩn có sẵn (ADR-013/014)."""
from __future__ import annotations

from typing import Optional, Sequence

import numpy as np

from mecanum_robot.camera_lidar_autocal import (R_LINK_TO_OPTICAL, default_laser_in_base,
                                                optical_from_laser, pose_matrix)


def base_from_optical(camera_xyz_base: Sequence[float], camera_rpy_base: Sequence[float]) -> np.ndarray:
    """4x4 T_base_opt: điểm trong camera_optical_frame → base_link."""
    t_opt_cam = np.eye(4)
    t_opt_cam[:3, :3] = R_LINK_TO_OPTICAL
    return pose_matrix(camera_xyz_base, camera_rpy_base) @ np.linalg.inv(t_opt_cam)


def frame_transforms(camera_xyz_base: Sequence[float], camera_rpy_base: Sequence[float],
                     laser_in_base: Optional[np.ndarray] = None) -> tuple[np.ndarray, np.ndarray]:
    """(T_base_opt, T_opt_laser) từ extrinsic YAML."""
    t_base_laser = default_laser_in_base() if laser_in_base is None else np.asarray(laser_in_base)
    return (base_from_optical(camera_xyz_base, camera_rpy_base),
            optical_from_laser(camera_xyz_base, camera_rpy_base, t_base_laser))
