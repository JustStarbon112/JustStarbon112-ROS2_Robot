"""Cảnh tổng hợp: sàn + tường 2 m + hộp 1 m (cao 0.40 m, nhô trên mặt quét LiDAR một phần)
và mặt bàn treo 0.30–0.45 m mà LiDAR (0.18 m) không thấy."""
import math

import numpy as np
import pytest

from mecanum_ai.cloud_builder import build_cloud, voxel_downsample
from mecanum_ai.depth_scale import (fit_frame, fit_inverse_depth, floor_depth, lidar_anchors,
                                    pixel_rays)
from mecanum_ai.geometry import frame_transforms
from mecanum_robot.camera_lidar_autocal import default_laser_in_base

W, H = 640, 480
K = np.array([[627.3, 0, 320.0], [0, 627.3, 240.0], [0, 0, 1]])
CAM_XYZ, CAM_RPY = (0.1766, 0.0, 0.1801), (0.0, 0.0, 0.0)
A_TRUE, B_TRUE = 0.5, 0.1          # 1/Z = a*d + b


def scene_hit(origin, dirs):
    """Khoảng cách t dọc tia (base) tới vật gần nhất trong cảnh; NaN nếu không trúng."""
    t_best = np.full(dirs.shape[0], np.inf)

    def plane_x(x0, ylim=None, zlim=None):
        with np.errstate(divide="ignore", invalid="ignore"):
            t = (x0 - origin[0]) / dirs[:, 0]
        p = origin + dirs * t[:, None]
        ok = t > 0
        if ylim:
            ok &= (p[:, 1] >= ylim[0]) & (p[:, 1] <= ylim[1])
        if zlim:
            ok &= (p[:, 2] >= zlim[0]) & (p[:, 2] <= zlim[1])
        np.minimum(t_best, np.where(ok, t, np.inf), out=t_best)

    with np.errstate(divide="ignore", invalid="ignore"):
        t_floor = -origin[2] / dirs[:, 2]
    np.minimum(t_best, np.where((dirs[:, 2] < 0) & (t_floor > 0), t_floor, np.inf), out=t_best)
    plane_x(2.0)                                         # tường
    plane_x(1.0, ylim=(-0.20, 0.20), zlim=(0.0, 0.40))   # hộp
    plane_x(1.4, ylim=(0.35, 0.80), zlim=(0.30, 0.45))   # mặt bàn treo (LiDAR không thấy)
    return np.where(np.isfinite(t_best), t_best, np.nan)


@pytest.fixture(scope="module")
def synthetic():
    T_base_opt, T_opt_laser = frame_transforms(CAM_XYZ, CAM_RPY)
    mh, mw = 196, 266
    cols = (np.arange(mw) + 0.5) * W / mw - 0.5
    rows = (np.arange(mh) + 0.5) * H / mh - 0.5
    uu, vv = np.meshgrid(cols, rows)
    rays = pixel_rays(uu.ravel(), vv.ravel(), K)              # optical, z=1
    dirs = (T_base_opt[:3, :3] @ rays.T).T
    t = scene_hit(T_base_opt[:3, 3], dirs)                    # Z_opt = t vì ray z = 1
    d = ((1.0 / t) - B_TRUE) / A_TRUE
    depth_map = d.reshape(mh, mw)
    # LiDAR: tia ngang ở độ cao laser.
    t_base_laser = default_laser_in_base()
    ang = np.radians(np.arange(-40, 40.5, 1.0))
    ldirs = np.column_stack((np.cos(ang), np.sin(ang), np.zeros_like(ang)))
    lr = scene_hit(t_base_laser[:3, 3], ldirs)
    pts_laser = ldirs * lr[:, None]
    return depth_map, pts_laser, T_base_opt, T_opt_laser


def test_fit_recovers_affine():
    rng = np.random.default_rng(1)
    z = rng.uniform(0.4, 3.0, 80)
    d = (1 / z - B_TRUE) / A_TRUE
    d[:10] += 3.0                                            # 12 % outlier
    fit = fit_inverse_depth(d, z)
    assert fit is not None
    assert fit.a == pytest.approx(A_TRUE, rel=1e-3) and fit.b == pytest.approx(B_TRUE, abs=1e-3)
    assert fit.inliers >= 70


def test_fit_rejects_too_few_or_inverted():
    assert fit_inverse_depth([1, 2, 3], [1, 0.5, 0.3]) is None
    z = np.linspace(0.5, 3, 30)
    assert fit_inverse_depth(-(1 / z), z) is None           # a < 0 vô nghĩa


def test_floor_depth_geometry():
    T_base_opt, _ = frame_transforms(CAM_XYZ, CAM_RPY)
    v = 240 + 627.3 * 0.1801 / 1.0                          # pixel sàn ở x 1 m trước camera
    z = floor_depth(np.array([320.0, 320.0]), np.array([v, 100.0]), K, T_base_opt)
    assert z[0] == pytest.approx(1.0, rel=1e-6)
    assert math.isnan(z[1])                                 # trên chân trời


def test_frame_fit_and_cloud(synthetic):
    depth_map, pts_laser, T_base_opt, T_opt_laser = synthetic
    u, v, z = lidar_anchors(pts_laser, T_opt_laser, K, W, H)
    assert u.size > 40
    fit = fit_frame(depth_map, u, v, z, K, T_base_opt, W, H)
    assert fit is not None and fit.rms_rel < 0.05  # rời rạc hoá bản đồ 266×196 ở mép vật
    cloud = build_cloud(depth_map, fit, K, T_base_opt, W, H, step_px=4)
    assert cloud.shape[1] == 3 and cloud.dtype == np.float32
    assert (cloud[:, 2] >= 0.03).all()                      # sàn bị loại
    box = cloud[(np.abs(cloud[:, 0] - 1.0) < 0.08) & (np.abs(cloud[:, 1]) < 0.2)]
    assert box.shape[0] > 10 and box[:, 2].max() > 0.30     # hộp có chiều cao
    table = cloud[(np.abs(cloud[:, 0] - 1.4) < 0.08) & (cloud[:, 1] > 0.35)]
    assert table.shape[0] > 3 and table[:, 2].min() > 0.25  # mặt bàn LiDAR không thấy
    assert (np.hypot(cloud[:, 0] - 0.1766, cloud[:, 1]) <= 3.0 + 1e-6).all()


def test_mask_removes_pixels(synthetic):
    depth_map, pts_laser, T_base_opt, T_opt_laser = synthetic
    u, v, z = lidar_anchors(pts_laser, T_opt_laser, K, W, H)
    fit = fit_frame(depth_map, u, v, z, K, T_base_opt, W, H)
    mask = np.ones((H, W), dtype=bool)
    assert build_cloud(depth_map, fit, K, T_base_opt, W, H, mask=mask).shape[0] == 0


def test_voxel_downsample():
    pts = np.array([[0.01, 0.01, 0.01], [0.02, 0.02, 0.02], [0.30, 0, 0]])
    out = voxel_downsample(pts, 0.05)
    assert out.shape == (2, 3)


def test_flat_scene_needs_prior(synthetic):
    """Mọi điểm LiDAR cùng 0.3 m (tấm bìa sát camera): không prior ⇒ None; có prior ⇒ chỉ chỉnh b."""
    depth_map, _, T_base_opt, _ = synthetic
    u = np.linspace(5, 630, 40)
    v = np.full_like(u, 240.0)
    z = np.full_like(u, 0.30)
    flat = np.full_like(depth_map, ((1 / 0.30) - B_TRUE) / A_TRUE)
    assert fit_frame(flat, u, v, z, K, T_base_opt, W, H) is None
    from mecanum_ai.depth_scale import ScaleFit
    prior = ScaleFit(A_TRUE, B_TRUE + 0.2, 0.0, 40, 40)
    fit = fit_frame(flat, u, v, z, K, T_base_opt, W, H, prior=prior)
    assert fit is not None and fit.a == A_TRUE and fit.b == pytest.approx(B_TRUE, abs=1e-6)



def test_pitch_from_box_edge_geometry():
    """Thùng cao 0.40 m, mặt trước cách camera 1.0 m; camera cao 0.18 m ngóc lên 10°."""
    import cv2
    from mecanum_ai.pitch_calib import find_top_edge_row, front_target, pitch_up_from_edge
    theta = math.radians(10.0)
    e = math.atan2(0.40 - 0.1801, 1.0)
    v_true = 240.0 - 627.3 * math.tan(e - theta)
    img = np.full((480, 640), 200, np.uint8)
    img[int(round(v_true)):, 250:390] = 60                       # thùng tối trên nền sáng
    pts = np.array([[0.1766 + 1.0, y] for y in np.linspace(-0.10, 0.10, 12)]
                   + [[3.0, 1.0], [2.5, -1.2]])
    tgt = front_target(pts, camera_x_m=0.1766)
    assert tgt is not None and tgt.forward_m == pytest.approx(1.0, abs=1e-6)
    v, strength = find_top_edge_row(img, 250, 390, 100, 470)
    assert v == pytest.approx(v_true, abs=1.0)
    est = pitch_up_from_edge(v, 0.40, tgt.forward_m, 0.1801, 627.3, 240.0)
    assert math.degrees(est) == pytest.approx(10.0, abs=0.2)


def test_apply_range_offset_extends_along_ray():
    from mecanum_ai.depth_scale import apply_range_offset
    pts = np.array([[0.819, 0.0, 0.0], [0.0, 1.0, 0.0], [0.6, 0.8, 0.0], [0.0, 0.0, 0.0]])
    out = apply_range_offset(pts, 0.014)
    assert out[0, 0] == pytest.approx(0.833)
    assert out[1] == pytest.approx([0.0, 1.014, 0.0])
    assert np.hypot(*out[2, :2]) == pytest.approx(1.014) and out[2, 1] / out[2, 0] == pytest.approx(0.8 / 0.6)
    assert out[3] == pytest.approx([0.0, 0.0, 0.0])
    assert apply_range_offset(pts, 0.0) is not None and np.allclose(apply_range_offset(pts, 0.0), pts)


def test_row_gain_flattens_vertical_bias(synthetic):
    """Model 'nghiêng' dọc (phần dưới gần hơn 5 %) ⇒ RowGain đúng làm hộp phẳng lại."""
    from mecanum_ai.depth_scale import RowGain, estimate_row_gain
    depth_map, pts_laser, T_base_opt, T_opt_laser = synthetic
    mh, mw = depth_map.shape
    rows = (np.arange(mh) + 0.5) * H / mh - 0.5
    ny = (rows - K[1, 2]) / K[1, 1]
    bias = 1.0 - 0.15 * np.clip(ny, 0, None)          # Z_model = Z_true * bias ⇒ 1/Z tăng
    inv_true = A_TRUE * depth_map + B_TRUE
    biased = ((inv_true / bias[:, None]) - B_TRUE) / A_TRUE
    u, v, z = lidar_anchors(pts_laser, T_opt_laser, K, W, H)
    fit = fit_frame(biased, u, v, z, K, T_base_opt, W, H, use_floor=False)
    samples_ny = np.linspace(-0.3, 0.38, 200)
    ratio = 1.0 / (1.0 - 0.15 * np.clip(samples_ny, 0, None))
    gain = estimate_row_gain(samples_ny, ratio, np.linspace(-0.35, 0.4, 16), anchor_ny=0.0)
    assert gain is not None
    box_before = build_cloud(biased, fit, K, T_base_opt, W, H, step_px=4)
    box_after = build_cloud(biased, fit, K, T_base_opt, W, H, step_px=4, row_gain=gain)
    def box_spread(c):
        b = c[(np.abs(c[:, 1]) < 0.18) & (c[:, 0] < 1.2)]
        return float(b[:, 0].max() - b[:, 0].min())
    assert box_spread(box_after) < box_spread(box_before)
    assert box_spread(box_after) < 0.04
    d = gain.to_dict()
    assert RowGain.from_dict(d) is not None and RowGain.from_dict({"ny": [0], "gain": [1]}) is None


def test_fit_survives_dominant_same_depth_cluster():
    """Mặt thùng chắn phần lớn khung: 35 điểm cùng 0.75 m (d nhiễu) + 15 điểm tường xa ⇒ vẫn fit được."""
    rng = np.random.default_rng(3)
    z = np.concatenate((np.full(35, 0.75), rng.uniform(1.6, 2.2, 15)))
    d = ((1 / z) - B_TRUE) / A_TRUE
    d[:35] += rng.normal(0, 0.02, 35)
    fit = fit_inverse_depth(d, z, min_inlier_ratio=0.3)
    assert fit is not None and fit.a > 0
    assert fit.depth(np.array([((1 / 0.75) - B_TRUE) / A_TRUE]))[0] == pytest.approx(0.75, rel=0.06)


def test_octomap_launch_params_and_remaps():
    import importlib.util
    from pathlib import Path
    spec = importlib.util.spec_from_file_location(
        "octo", Path(__file__).resolve().parents[1] / "launch" / "octomap.launch.py")
    mod = importlib.util.module_from_spec(spec)
    try:
        spec.loader.exec_module(mod)
    except ModuleNotFoundError as exc:
        pytest.skip(f"launch không có trong môi trường: {exc}")
    p = mod.OCTOMAP_PARAMS
    assert p["frame_id"] == "map" and p["resolution"] == 0.05
    assert p["occupancy_min_z"] > 0.0 and p["occupancy_max_z"] <= 0.6


def test_octomap_subscriber_switches_mapping_rate():
    pytest.importorskip("rclpy")
    from mecanum_ai.depth_3d_node import any_octomap_subscriber
    assert any_octomap_subscriber(["controller_server", "octomap_server"])
    assert not any_octomap_subscriber(["controller_server", "local_costmap"])
    assert not any_octomap_subscriber([])


def test_camera_hub_snapshot_without_frame_returns_503_not_unicode_error():
    """Regression: send_error với reason tiếng Việt ném UnicodeEncodeError (dòng trạng thái latin-1)."""
    import threading
    import time
    import urllib.error
    import urllib.request
    from http.server import ThreadingHTTPServer

    from mecanum_ai.camera_hub import FrameStore, make_handler
    store = FrameStore()
    store.upstream_error = "<urlopen error timed out>"
    server = ThreadingHTTPServer(("127.0.0.1", 0), make_handler(store, time.monotonic()))
    threading.Thread(target=server.serve_forever, daemon=True).start()
    try:
        with pytest.raises(urllib.error.HTTPError) as err:
            urllib.request.urlopen(f"http://127.0.0.1:{server.server_address[1]}/snapshot", timeout=5)
        assert err.value.code == 503
        assert "Chưa có frame" in err.value.read().decode("utf-8")
    finally:
        server.shutdown()


def test_camera_hub_client_gone_before_503_is_silent(capsys):
    """Log 2026-11-17: client timeout 1 s đóng trước khi hub gửi 503 ⇒ BrokenPipe traceback lặp lại."""
    import socket
    import threading
    import time
    from http.server import ThreadingHTTPServer

    from mecanum_ai.camera_hub import FrameStore, make_handler
    server = ThreadingHTTPServer(("127.0.0.1", 0), make_handler(FrameStore(), time.monotonic()))
    threading.Thread(target=server.serve_forever, daemon=True).start()
    try:
        t0 = time.monotonic()
        with socket.create_connection(server.server_address, timeout=2) as c:
            c.sendall(b"GET /snapshot HTTP/1.0\r\n\r\n")
            c.settimeout(2)
            assert b"503" in c.recv(64) and time.monotonic() - t0 < 1.0     # 503 tới trước timeout 1 s của client
        for _ in range(3):
            c = socket.create_connection(server.server_address, timeout=2)
            c.sendall(b"GET /snapshot HTTP/1.0\r\n\r\n")
            c.setsockopt(socket.SOL_SOCKET, socket.SO_LINGER, b"\x01\x00\x00\x00\x00\x00\x00\x00")
            c.close()                                                        # RST ngay
        time.sleep(1.2)
    finally:
        server.shutdown()
    assert "Traceback" not in capsys.readouterr().err


def test_octomap_kick_point_is_filtered_out_of_saved_map():
    """ADR-029: điểm kích phải nằm ngoài dải z octomap chèn ⇒ không sửa bản đồ đã lưu."""
    import importlib.util
    from pathlib import Path

    from mecanum_ai.octomap_kick import KICK_Z_M, kick_cloud
    path = Path(__file__).resolve().parents[1] / "launch" / "octomap.launch.py"
    spec = importlib.util.spec_from_file_location("octo", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    assert KICK_Z_M > mod.OCTOMAP_PARAMS["point_cloud_max_z"] + 1.0
    assert kick_cloud().width == 1 and "mecanum_ai.octomap_kick" in path.read_text()


# ---------------------------------------------------------------- ADR-033: B+ (metric, EMA, lọc biên, RGB)
def test_metric_scale_fit_ignores_outliers_and_needs_points():
    from mecanum_ai.depth_scale import fit_metric_scale
    rng = np.random.default_rng(3)
    z = rng.uniform(0.8, 2.5, 40)
    d = z / 1.12 * (1 + rng.normal(0, 0.01, 40))     # model metric lệch thang 12 %
    d[:5] *= 1.6                                      # 5 điểm neo sai (biên vật / thùng đen)
    fit = fit_metric_scale(d, z)
    assert fit.s == pytest.approx(1.12, rel=0.02) and fit.inliers >= 33
    assert fit.depth(np.array([1.0]))[0] == pytest.approx(1.12, rel=0.02)
    assert fit_metric_scale(d[:3], z[:3]) is None


def test_scale_ema_smooths_rejects_jumps_and_keeps_last_scale():
    from mecanum_ai.depth_scale import MetricScaleFit, ScaleEma
    ema = ScaleEma(alpha=0.5, max_jump=0.15, max_age_s=10)
    f = lambda s: MetricScaleFit(s, 0.01, 10, 12)
    assert ema.update(f(1.0), 0.0) == pytest.approx(1.0)
    assert ema.update(f(1.10), 1.0) == pytest.approx((1.0 * 1.10) ** 0.5, rel=1e-6)
    s_before = ema.s
    assert ema.update(f(2.0), 2.0) == pytest.approx(s_before)          # nhảy 90 % ⇒ bỏ
    assert ema.update(None, 3.0) == pytest.approx(s_before)            # không có neo ⇒ dùng thang gần nhất
    ema.update(f(2.0), 4.0); ema.update(f(2.0), 5.0)
    assert ema.s == pytest.approx(2.0)                                 # 3 lần liên tiếp ⇒ chấp nhận cảnh mới
    assert ema.update(None, 30.0) is None                              # quá cũ


def test_edge_mask_removes_flying_pixels_at_object_border():
    from mecanum_ai.depth_scale import edge_mask
    z = np.full((40, 60), 2.5)
    z[10:30, 15:40] = 1.0                                              # vật trước nền
    m = edge_mask(z, 0.06, dilate=1)
    assert m[20, 14] and m[20, 15] and m[20, 39]                      # biên trái/phải
    assert not m[20, 27] and not m[5, 5]                              # giữa vật và nền giữ lại


def test_build_cloud_edge_filter_and_rgb_colors():
    from mecanum_ai.depth_scale import MetricScaleFit
    K = np.array([[600.0, 0, 320], [0, 600.0, 240], [0, 0, 1]])
    T_base_opt = frame_transforms((0.18, 0.0, 0.14), (0.0, 0.0, 0.0))[0]
    depth = np.full((196, 266), 2.0)
    depth[60:150, 90:180] = 1.0                                        # thùng 1 m trước nền 2 m
    fit = MetricScaleFit(1.0, 0.0, 10, 10)
    plain = build_cloud(depth, fit, K, T_base_opt, 640, 480, step_px=4, voxel_m=0.0, max_height_m=1.0)
    clean = build_cloud(depth, fit, K, T_base_opt, 640, 480, step_px=4, voxel_m=0.0, max_height_m=1.0, edge_rel_thresh=0.06)
    assert 0 < len(clean) < len(plain)
    img = np.zeros((240, 320, 3), np.uint8)
    img[..., 2] = 200                                                  # đỏ (BGR)
    pts, rgb = build_cloud(depth, fit, K, T_base_opt, 640, 480, step_px=8, voxel_m=0.05, max_height_m=1.0, image_bgr=img)
    assert len(pts) == len(rgb) and rgb.dtype == np.uint8 and np.all(rgb[:, 0] == 200) and np.all(rgb[:, 2] == 0)
