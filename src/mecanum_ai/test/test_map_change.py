"""ADR-048: bộ lọc đối chiếu bản đồ — chỉ vật MỚI, nhiều nguồn xác nhận (như EKF), vật đi ⇒ xoá."""
import numpy as np

from mecanum_ai.map_change import MapChangeFilter


def room(n=60, res=0.05):
    g = np.zeros((n, n), np.int8)
    g[0, :] = g[-1, :] = g[:, 0] = g[:, -1] = 100        # tường bao (map cũ)
    return MapChangeFilter(g.reshape(-1), n, n, res, (0.0, 0.0))


def test_lidar_two_scans_confirm_new_obstacle_and_ignore_map_walls():
    f = room()
    box = np.array([[1.5, 1.5], [1.52, 1.5]])
    wall = np.array([[0.02, 1.0]])                        # điểm trên tường map ⇒ không phải vật mới
    f.add_lidar((0.5, 1.5), np.vstack([box, wall]))
    assert not f.confirmed().any()                        # 1 lần quét chưa đủ
    f.add_lidar((0.5, 1.5), np.vstack([box, wall]))
    conf = f.confirmed()
    assert conf.any() and not conf[:, :3].any()           # vật giữa phòng: có; tường: không


def test_single_camera_frame_noise_not_enough_but_lidar_plus_camera_is():
    f = room()
    p = np.array([[2.0, 1.0]])
    f.add_depth((0.5, 1.0), p)
    f.add_yolo(p)
    assert not f.confirmed().any()                        # depth + YOLO cùng 1 khung: YOLO lấy vị trí từ chính depth ⇒ chưa đủ độc lập
    g = room()
    g.add_depth((0.5, 1.0), p)
    assert not g.confirmed().any()                        # chỉ 1 khung depth ⇒ nhiễu, chưa tin
    g.add_lidar((0.5, 1.0), p)
    assert g.confirmed().any()                            # LiDAR + camera cùng thấy ⇒ xác nhận


def test_camera_scale_reduces_camera_evidence_without_touching_lidar():
    f = room()
    p = np.array([[2.0, 1.0]])
    f.add_depth((0.5, 1.0), p, scale=0.25)
    f.add_yolo(p, scale=0.25)
    assert not f.confirmed().any()      # camera bị giảm trọng số ⇒ chưa đủ xác nhận
    f.add_lidar((0.5, 1.0), p)
    f.add_lidar((0.5, 1.0), p)
    assert f.confirmed().any()          # LiDAR 2 lần vẫn xác nhận được


def test_camera_scale_one_keeps_baseline_behaviour():
    f = room()
    p = np.array([[2.0, 1.0]])
    for _ in range(3):
        f.add_depth((0.5, 1.0), p, scale=1.0)
    assert f.confirmed().any()


def test_obstacle_removed_clears_and_low_object_not_cleared_by_lidar():
    f = room()
    p = np.array([[1.5, 1.5]])
    for _ in range(3):
        f.add_lidar((0.5, 1.5), p)
    assert f.confirmed().any()
    for _ in range(12):                                   # vật đi: tia LiDAR xuyên qua tới tường
        f.add_lidar((0.5, 1.5), np.array([[2.9, 1.5]]))
    assert not f.confirmed()[25:35, 25:35].any()
    g = room()
    low = np.array([[1.5, 1.0]])
    for _ in range(3):
        g.add_depth((0.5, 1.0), low)                      # hộp thấp: chỉ camera thấy
    for _ in range(10):
        g.add_lidar((0.5, 1.0), np.array([[2.9, 1.0]]))   # LiDAR quét QUA phía trên ⇒ không được xoá lưới camera
    assert g.confirmed().any()


def test_path_status_blocked_ahead():
    f = room()
    for _ in range(3):
        f.add_lidar((0.5, 1.5), np.array([[1.5, 1.5]]))
    plan = np.column_stack([np.linspace(0.5, 2.5, 41), np.full(41, 1.5)])
    st = f.path_status(plan, (0.5, 1.5))
    assert st["clear"] is False and 0.8 <= st["blocked_at_m"] <= 1.05 and st["sources"] == ["LiDAR"]
    side = np.column_stack([np.linspace(0.5, 2.5, 41), np.full(41, 2.4)])
    assert f.path_status(side, (0.5, 2.4))["clear"] is True
    assert f.grid_values().max() == 100


def _room_scan(center, yaw_err_deg=0.0, n=60, res=0.05, box=None):
    """Quét 360° phòng vuông 3×3 m (tường ở ô 0 / n-1) từ ``center``; ``yaw_err_deg`` = AMCL lệch hướng."""
    lo, hi = res * 0.5, (n - 0.5) * res
    pts = []
    for a in np.radians(np.arange(0, 360, 2)):
        dx, dy = np.cos(a), np.sin(a)
        ts = [t for t in ((lo - center[0]) / dx if dx < 0 else (hi - center[0]) / dx if dx > 0 else np.inf,
                          (lo - center[1]) / dy if dy < 0 else (hi - center[1]) / dy if dy > 0 else np.inf) if t > 0]
        t = min(ts)
        if box is not None and abs(dy) < 0.02 and dx > 0:
            t = min(t, box - center[0])
        pts.append((t * dx, t * dy))
    e = np.radians(yaw_err_deg)
    R = np.array([[np.cos(e), -np.sin(e)], [np.sin(e), np.cos(e)]])
    return np.asarray(center) + np.asarray(pts) @ R.T


def test_adr050_mislocalized_scan_is_not_learned_as_new_obstacles():
    f = room()
    bad = _room_scan((1.5, 1.5), yaw_err_deg=15.0)            # như ảnh: scan xoay ~15° so với map
    for _ in range(5):
        assert f.add_lidar((1.5, 1.5), bad) is False
    assert not f.confirmed().any() and f.localized_ok is False
    plan = np.column_stack([np.linspace(1.5, 2.5, 21), np.full(21, 1.5)])
    assert f.path_status(plan, (1.5, 1.5)).get("localized_ok") is False
    g = room()
    good = _room_scan((1.0, 1.5), box=2.0)                    # định vị đúng + thùng giữa phòng
    for _ in range(3):
        assert g.add_lidar((1.0, 1.5), good) is True
    conf = g.confirmed()
    assert conf.any() and conf.sum() <= 6                     # chỉ thùng, không phải tường


def test_adr050_evidence_decays_when_not_seen():
    f = room()
    for _ in range(3):
        f.add_lidar((0.5, 1.5), np.array([[1.5, 1.5]]))
    assert f.confirmed().any()
    for _ in range(400):
        f.decay_step()
    assert not f.confirmed().any()
