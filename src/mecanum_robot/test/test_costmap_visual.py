"""ADR-023: cloud costmap dự phòng dựng bằng numpy, đủ độ phân giải, khớp cách cũ từng ô."""
import math
import random
import struct

from mecanum_robot.costmap_palette import costmap_cloud_payload, costmap_cost_rgb, costmap_level_to_byte


def _old_payload(data, width, height, resolution, ox, oy, yaw, step):
    c, s = math.cos(yaw), math.sin(yaw)
    out = bytearray()
    for row in range(0, height, step):
        for column in range(0, width, step):
            value = int(data[row * width + column])
            if value <= 0:
                continue
            lx, ly = (column + 0.5 * step) * resolution, (row + 0.5 * step) * resolution
            red, green, blue = costmap_cost_rgb(costmap_level_to_byte(value))
            out.extend(struct.pack("<fffI", ox + c * lx - s * ly, oy + s * lx + c * ly, 0.015,
                                   (red << 16) | (green << 8) | blue))
    return bytes(out)


def test_numpy_payload_matches_per_cell_loop():
    random.seed(3)
    w, h = 37, 23
    data = [random.choice([-1, 0, 0, 0, 5, 50, 98, 99, 100]) for _ in range(w * h)]
    new = costmap_cloud_payload(data, w, h, 0.05, -1.2, 0.7, math.radians(20))
    old = _old_payload(data, w, h, 0.05, -1.2, 0.7, math.radians(20), 1)
    assert len(new) == len(old)
    for a, b in zip(struct.iter_unpack("<fffI", new), struct.iter_unpack("<fffI", old)):
        assert abs(a[0] - b[0]) < 1e-5 and abs(a[1] - b[1]) < 1e-5 and a[3] == b[3]


def test_full_resolution_up_to_limit_and_empty():
    w = h = 400  # 160k ô < 250k ⇒ không lấy mẫu thưa (trước đây bước 3)
    data = [100] * (w * h)
    assert len(costmap_cloud_payload(data, w, h, 0.025, 0, 0, 0)) == 16 * w * h
    assert costmap_cloud_payload([0, -1, 0, 0], 2, 2, 0.05, 0, 0, 0) == b""


def test_global_costmap_static_plus_lidar():
    """ADR-050 (thay ADR-041): global = map tĩnh + inflation; LiDAR chỉ ở local (scan lệch định vị phủ kín global)."""
    from pathlib import Path

    import yaml
    params = yaml.safe_load((Path(__file__).resolve().parents[1] / "config" / "nav2_params.yaml").read_text())
    glob = params["global_costmap"]["global_costmap"]["ros__parameters"]
    local = params["local_costmap"]["local_costmap"]["ros__parameters"]
    assert glob["plugins"] == ["static_layer", "inflation_layer"]
    assert "obstacle_layer" in local["plugins"]


def test_rviz_draws_costmap_with_single_mesh_layer():
    """WSLg/llvmpipe: one MarkerArray mesh layer; native Map/cloud duplicates stay off."""
    from pathlib import Path

    import yaml
    for name in ("mecanum_nav2.rviz", "mecanum_mapping.rviz"):
        cfg = yaml.safe_load((Path(__file__).resolve().parents[1] / "rviz" / name).read_text())
        displays = cfg["Visualization Manager"]["Displays"]
        maps = {d["Topic"]["Value"]: d for d in displays if d.get("Class") == "rviz_default_plugins/Map"}
        for topic in ("/global_costmap/costmap_visual", "/local_costmap/costmap_visual"):
            assert maps[topic]["Color Scheme"] == "costmap" and maps[topic]["Enabled"] is False
            assert maps[topic]["Topic"]["Durability Policy"] == "Transient Local"
        clouds = [d for d in displays if d.get("Class") == "rviz_default_plugins/PointCloud2"
                  and "costmap" in d["Topic"]["Value"]]
        assert len(clouds) == 2 and all(d["Enabled"] is False and d["Size (m)"] == 0.025 for d in clouds)
        assert all(d["Decay Time"] == 0 for d in clouds)
        meshes = {d["Topic"]["Value"]: d for d in displays if d.get("Class") == "rviz_default_plugins/MarkerArray"
                  and "costmap/visual_mesh" in d["Topic"]["Value"]}
        assert set(meshes) == {"/global_costmap/visual_mesh", "/local_costmap/visual_mesh"}
        assert all(d["Enabled"] is True and d["Topic"]["Durability Policy"] == "Transient Local"
                   for d in meshes.values())


def test_controller_relays_costmap_and_saves_slam_free_threshold():
    from pathlib import Path
    pkg = Path(__file__).resolve().parents[1] / "mecanum_robot"
    controller = (pkg / "laptop_controller.py").read_text()
    assert '"/global_costmap/costmap_visual"' in controller and '"costmap_render", "auto"' in controller
    launch = (pkg.parent / "launch" / "state_estimation.launch.py").read_text()
    assert 'executable="costmap_visualizer"' in launch
    dashboard = (pkg / "dashboard.py").read_text()
    assert '"--free", str(SLAM_FREE_THRESH)' in dashboard


def test_costmap_render_mode_auto_follows_software_gl(monkeypatch):
    """llvmpipe: display Map lỗi shader ⇒ lưới tam giác (mesh); GPU ⇒ display Map gốc; cloud chỉ khi ép."""
    from mecanum_robot.costmap_palette import costmap_render_mode
    monkeypatch.delenv("MECANUM_COSTMAP_RENDER", raising=False)
    assert costmap_render_mode("auto", software_gl=True) == "mesh"
    assert costmap_render_mode("auto", software_gl=False) == "grid"
    assert costmap_render_mode("cloud", software_gl=False) == "cloud"
    assert costmap_render_mode("grid", software_gl=True) == "grid"
    assert costmap_render_mode("auto", software_gl=False, legacy_cloud_enabled=True) == "cloud"
    assert costmap_render_mode("", software_gl=True) == "mesh"
    monkeypatch.setenv("MECANUM_COSTMAP_RENDER", "cloud")
    assert costmap_render_mode("auto", software_gl=True) == "cloud"


def test_fine_costmap_is_max_pooled_to_display_cell():
    """Costmap 0.0125 m → ô hiển thị 0.025 m: gộp 2×2 bằng max, giữ 100/99, ít điểm hơn 4×, toạ độ tâm khối."""
    w = h = 8
    data = [0] * (w * h)
    data[0] = 100            # ô (0,0) tường
    data[1 * w + 3] = 99     # ô (3,1) cyan
    data[5 * w + 5] = 50
    payload = costmap_cloud_payload(data, w, h, 0.0125, 0.0, 0.0, 0.0)
    points = list(struct.iter_unpack("<fffI", payload))
    assert len(points) == 3
    by_pos = {(round(p[0], 4), round(p[1], 4)): p[3] for p in points}
    r, g, b = costmap_cost_rgb(254)
    assert by_pos[(0.0125, 0.0125)] == (r << 16) | (g << 8) | b          # khối (0,0) giữ tím
    r, g, b = costmap_cost_rgb(253)
    assert by_pos[(0.0375, 0.0125)] == (r << 16) | (g << 8) | b          # khối (1,0) giữ cyan
    full = costmap_cloud_payload([100] * (w * h), w, h, 0.0125, 0, 0, 0)
    assert len(full) == 16 * (w // 2) * (h // 2)
    odd = costmap_cloud_payload([100] * 9, 3, 3, 0.0125, 0, 0, 0)        # 3×3 → pad thành 2×2 khối
    assert len(odd) == 16 * 4


def test_rectangles_cover_every_cell_exactly():
    """Hình chữ nhật gộp phủ đúng mọi ô > 0, không chồng, ít hơn nhiều so với số ô."""
    import numpy as np

    from mecanum_robot.costmap_palette import costmap_rectangles
    rng = np.random.default_rng(4)
    grid = np.zeros((60, 70), np.int16)
    grid[10:50, 20:24] = 100                    # tường
    grid[10:50, 16:20] = 99                     # dải cyan
    grid[10:50, 12:16] = 60                     # inflation
    grid[rng.integers(0, 60, 40), rng.integers(0, 70, 40)] = 30
    grid[5, 5] = -1                             # chưa biết: bỏ
    rects = costmap_rectangles(grid)
    rebuilt = np.zeros_like(grid)
    cover = np.zeros(grid.shape, np.int32)
    for x0, y0, x1, y1, v in rects:
        rebuilt[y0:y1, x0:x1] = v
        cover[y0:y1, x0:x1] += 1
    positive = grid > 0
    assert np.array_equal(rebuilt[positive], grid[positive]) and np.all(rebuilt[~positive] == 0)
    assert cover.max() == 1
    assert len(rects) < 0.15 * np.count_nonzero(positive)   # 40 đốm lẻ ngẫu nhiên tự nó đã là 40 hình


def test_mesh_arrays_triangles_and_colors():
    import math

    import numpy as np

    from mecanum_robot.costmap_palette import costmap_cost_rgb, costmap_mesh_arrays
    w, h = 4, 2
    data = [100, 100, 0, 99,
            100, 100, 0, -1]
    xyz, rgba = costmap_mesh_arrays(data, w, h, 0.05, 1.0, 2.0, 0.0, z=0.01, alpha=0.7)
    assert xyz.shape == (12, 3) and rgba.shape == (12, 4)           # 2 hình chữ nhật × 6 đỉnh
    assert np.allclose(xyz[:, 2], 0.01) and np.allclose(rgba[:, 3], 0.7)
    assert np.allclose(xyz[:, 0].min(), 1.0) and np.allclose(xyz[:, 0].max(), 1.2)
    purple = np.array(costmap_cost_rgb(254)) / 255.0
    assert any(np.allclose(c[:3], purple) for c in rgba)
    xyz_r, _ = costmap_mesh_arrays(data, w, h, 0.05, 0.0, 0.0, math.pi / 2)  # xoay 90°: x → y
    assert np.allclose(xyz_r[:, 0].max(), 0.0, atol=1e-6) and xyz_r[:, 1].max() > 0.15


def test_visualizer_builds_marker_from_grid():
    import pytest
    pytest.importorskip("visualization_msgs")
    from nav_msgs.msg import OccupancyGrid

    from mecanum_robot.costmap_visualizer import grid_signature, mesh_marker
    msg = OccupancyGrid()
    msg.header.frame_id = "map"
    msg.info.width, msg.info.height, msg.info.resolution = 4, 2, 0.05
    msg.info.origin.orientation.w = 1.0
    msg.data = [100, 100, 0, 99, 100, 100, 0, -1]
    marker = mesh_marker(msg, "global_costmap", 0.8, 0.01)
    assert marker.type == marker.TRIANGLE_LIST and len(marker.points) == 12 == len(marker.colors)
    assert marker.header.frame_id == "map" and marker.frame_locked
    sig = grid_signature(msg)
    msg.data = [100, 100, 0, 99, 100, 100, 0, 0]
    assert grid_signature(msg) != sig


def test_demo_palette_matches_reference_style():
    """Bảng hiển thị kiểu ảnh mẫu: tường tím, cyan giữ chuẩn; 1–98 tím→xanh tím, không đỏ/nâu, nhạt dần ra ngoài."""
    from mecanum_robot.costmap_palette import demo_costmap_rgba
    assert demo_costmap_rgba(100) == (1.0, 0.0, 1.0, 1.0)
    assert demo_costmap_rgba(99) == (0.0, 1.0, 1.0, 1.0)
    assert demo_costmap_rgba(0)[3] == 0.0 and demo_costmap_rgba(-1)[3] == 0.0
    for level in range(1, 99):
        r, g, b, a = demo_costmap_rgba(level)
        assert r * 255 <= 125.5 and b * 255 >= 169.5
    assert demo_costmap_rgba(97)[3] > demo_costmap_rgba(45)[3] > demo_costmap_rgba(2)[3]


def test_mesh_crop_keeps_only_window():
    import numpy as np

    from mecanum_robot.costmap_palette import costmap_mesh_arrays
    w = h = 10
    data = [100] * (w * h)
    xyz, rgba = costmap_mesh_arrays(data, w, h, 0.1, 0.0, 0.0, 0.0, cell_m=0.0, palette="demo", crop=(3, 3, 7, 7))
    assert xyz.shape[0] == 6                                          # một hình chữ nhật 4×4 ô
    assert np.isclose(xyz[:, 0].min(), 0.3) and np.isclose(xyz[:, 0].max(), 0.7)
    assert np.isclose(xyz[:, 1].min(), 0.3) and np.isclose(xyz[:, 1].max(), 0.7)
    assert np.allclose(rgba[:, :3], [1.0, 0.0, 1.0])
    empty, _ = costmap_mesh_arrays(data, w, h, 0.1, 0, 0, 0, crop=(20, 20, 30, 30))
    assert empty.shape == (0, 3)


def test_local_marker_is_cropped_with_window():
    import pytest
    pytest.importorskip("visualization_msgs")
    from nav_msgs.msg import OccupancyGrid

    from mecanum_robot.costmap_visualizer import local_view_crop, mesh_marker, window_marker
    msg = OccupancyGrid()
    msg.header.frame_id = "odom"
    msg.info.width = msg.info.height = 240                            # 6 m @ 0.025
    msg.info.resolution = 0.025
    msg.info.origin.position.x = msg.info.origin.position.y = -3.0
    msg.info.origin.orientation.w = 1.0
    msg.data = [100] * (240 * 240)
    crop = local_view_crop(msg, 2.0)
    assert crop == (80, 80, 160, 160)
    marker = mesh_marker(msg, "local_costmap", 0.8, 0.02, crop=crop)
    xs = [p.x for p in marker.points]
    assert abs(min(xs) + 1.0) < 1e-6 and abs(max(xs) - 1.0) < 1e-6    # chỉ 2×2 m quanh tâm
    box = window_marker(msg, 2.0)
    assert box.type == box.CUBE and abs(box.pose.position.x) < 1e-9 and box.scale.x == 2.0
    assert box.color.a == 0.18


def _room_levels(n=80, wall_col=10):
    """Lưới 80×80 @ 0.025 m: tường dọc ở cột ``wall_col`` (100) + dải inscribed 6 ô mỗi bên (99)."""
    import numpy as np
    g = np.zeros((n, n), np.int16)
    g[:, max(0, wall_col - 6):wall_col + 7] = 99
    g[:, wall_col] = 100
    return g


def test_new_obstacle_mask_hides_known_walls_keeps_new_box():
    import math

    import numpy as np

    from mecanum_robot.costmap_palette import new_obstacle_mask
    glob = _room_levels()
    local = np.zeros((80, 80), np.int16)
    local[:, 12] = 100                       # cùng tường nhưng lệch 2 ô (5 cm, AMCL) ⇒ trong dải cyan toàn cục ⇒ bỏ
    local[:, 11] = 99
    local[40:44, 50:54] = 100                # hộp mới giữa phòng ⇒ giữ
    mask = new_obstacle_mask(local, 0.025, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), glob, 0.025, (0.0, 0.0, 0.0))
    assert not mask[:, 11:13].any()
    assert mask[40:44, 50:54].all() and mask.sum() == 16
    # Ngoài lưới toàn cục ⇒ coi là mới
    far = new_obstacle_mask(local, 0.025, (5.0, 5.0, 0.0), (0.0, 0.0, 0.0), glob, 0.025, (0.0, 0.0, 0.0))
    assert far[:, 12].all()
    # TF map←odom: odom lệch +1 m theo x; hộp tại odom x≈1.3 m ⇒ map x≈2.3 m (ngoài lưới 2 m) ⇒ giữ; tường tại odom
    # x=0.31 ⇒ map 1.31 (không có tường toàn cục ở đó) ⇒ giữ
    shifted = new_obstacle_mask(local, 0.025, (0.0, 0.0, 0.0), (1.0, 0.0, 0.0), glob, 0.025, (0.0, 0.0, 0.0))
    assert shifted[:, 12].all()
    # Xoay 90°: tường dọc cục bộ (cột 12) thành tường ngang trong map ⇒ không trùng tường dọc toàn cục ⇒ giữ
    rotated = new_obstacle_mask(local, 0.025, (0.0, 0.0, 0.0), (2.0, 0.0, math.pi / 2), glob, 0.025, (0.0, 0.0, 0.0))
    assert rotated[:, 12].sum() > 0


def test_local_new_obstacles_marker_only_new_cells():
    import numpy as np
    import pytest
    pytest.importorskip("visualization_msgs")
    from nav_msgs.msg import OccupancyGrid

    from mecanum_robot.costmap_visualizer import NEW_OBSTACLE_RGBA, new_obstacles_marker
    def grid(levels, frame):
        msg = OccupancyGrid()
        msg.header.frame_id = frame
        msg.info.height, msg.info.width = levels.shape
        msg.info.resolution = 0.025
        msg.info.origin.orientation.w = 1.0
        msg.data = levels.ravel().astype(int).tolist()
        return msg
    glob = grid(_room_levels(), "map")
    levels = np.zeros((80, 80), np.int16)
    levels[:, 11] = 99
    levels[:, 12] = 100
    levels[40:44, 50:54] = 100
    local = grid(levels, "odom")
    marker = new_obstacles_marker(local, glob, (0.0, 0.0, 0.0), 2.0)
    assert len(marker.points) == 6                    # đúng một hình chữ nhật: hộp mới
    c = marker.colors[0]
    assert (round(c.r, 3), round(c.a, 2)) == (round(NEW_OBSTACLE_RGBA[0], 3), 0.95)
    assert len(new_obstacles_marker(local, glob, None, 2.0).points) == 0        # chưa có TF ⇒ không vẽ
    assert len(new_obstacles_marker(local, None, (0.0, 0.0, 0.0), 2.0).points) == 0


def test_local_new_obstacles_marker_adds_observed_halo_without_touching_cost():
    import numpy as np
    import pytest
    pytest.importorskip("visualization_msgs")
    from nav_msgs.msg import OccupancyGrid

    from mecanum_robot.costmap_visualizer import NEW_OBSTACLE_HALO_RGBA, new_obstacles_marker
    from mecanum_robot.costmap_palette import new_obstacle_halo_mask, new_obstacle_mask

    def grid(levels, frame):
        msg = OccupancyGrid()
        msg.header.frame_id = frame
        msg.info.height, msg.info.width = levels.shape
        msg.info.resolution = 0.025
        msg.info.origin.orientation.w = 1.0
        msg.data = levels.ravel().astype(int).tolist()
        return msg

    glob = grid(_room_levels(), "map")
    levels = np.zeros((80, 80), np.int16)
    levels[38:46, 48:56] = 50            # inflation thật trong local costmap
    levels[40:44, 50:54] = 100
    local = grid(levels, "odom")
    seed = new_obstacle_mask(levels, 0.025, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0),
                             _room_levels(), 0.025, (0.0, 0.0, 0.0))
    halo = new_obstacle_halo_mask(levels, 0.025, seed, 0.34)
    assert halo.any() and not (halo & seed).any()
    before = levels.copy()
    marker = new_obstacles_marker(local, glob, (0.0, 0.0, 0.0), 2.0, halo_m=0.34)
    # 6 vertices solid + at least one halo cell, all from real local levels.
    assert len(marker.points) > 6
    assert any(abs(round(c.r, 3) - round(NEW_OBSTACLE_HALO_RGBA[0], 3)) < 1e-6 for c in marker.colors)
    assert np.array_equal(levels, before)       # visualization never mutates cost data
