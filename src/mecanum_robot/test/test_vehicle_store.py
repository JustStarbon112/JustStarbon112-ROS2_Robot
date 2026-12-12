"""ADR-044: một nguồn thông số xe — tab Thông số xe ⇒ odometry, Nav2, AI."""
from pathlib import Path

import pytest
import yaml

from mecanum_robot import vehicle_store as vs
from mecanum_robot.nav2_vehicle import apply_vehicle_to_nav2

PARAMS = yaml.safe_load((Path(__file__).resolve().parents[1] / "config" / "nav2_params.yaml").read_text())


def test_derived_defaults_match_current_hand_tuned_values():
    d = vs.derived()
    assert d["max_wheel_speed_mps"] == pytest.approx(0.2513, abs=1e-4)      # 60 rpm × 2π × 0.04 / 60
    assert d["half_span_m"] == pytest.approx(0.2237575)
    assert (d["half_length_m"], d["half_width_m"]) == pytest.approx((0.19, 0.14))
    assert d["max_accel_mps2"] == pytest.approx(0.863, abs=1e-3)
    assert vs.footprint_string() == PARAMS["local_costmap"]["local_costmap"]["ros__parameters"]["footprint"]


def test_store_roundtrip_and_missing_file(tmp_path):
    f = tmp_path / "vehicle.yaml"
    assert vs.load(f) == vs.DEFAULTS
    assert vs.save({"wheel_diameter_m": 0.1, "mass_kg": 6.0}, f)
    got = vs.load(f)
    assert got["wheel_diameter_m"] == 0.1 and got["mass_kg"] == 6.0 and got["gear_ratio"] == 103.0
    with pytest.raises(ValueError):
        vs.save({"mass_kg": -1}, f)


def test_nav2_unchanged_with_default_vehicle():
    assert apply_vehicle_to_nav2(PARAMS, dict(vs.DEFAULTS)) == PARAMS          # xe hiện tại ⇒ Nav2 y hệt (an toàn)


def test_nav2_follows_changed_vehicle():
    big_wheel = apply_vehicle_to_nav2(PARAMS, {**vs.DEFAULTS, "wheel_diameter_m": 0.10})
    mppi = big_wheel["controller_server"]["ros__parameters"]["FollowPath"]
    assert mppi["vx_max"] == pytest.approx(0.25 * 1.25) and mppi["vy_max"] == pytest.approx(0.18 * 1.25)
    assert big_wheel["velocity_smoother"]["ros__parameters"]["max_velocity"][0] == pytest.approx(0.3125)
    wide = apply_vehicle_to_nav2(PARAMS, {**vs.DEFAULTS, "chassis_length_m": 0.50, "chassis_width_m": 0.40})
    local = wide["local_costmap"]["local_costmap"]["ros__parameters"]
    assert local["footprint"] == "[[0.26, 0.21], [0.26, -0.21], [-0.26, -0.21], [-0.26, 0.21]]"
    assert local["inflation_layer"]["inflation_radius"] >= (0.26 ** 2 + 0.21 ** 2) ** 0.5
    heavy = apply_vehicle_to_nav2(PARAMS, {**vs.DEFAULTS, "mass_kg": 12.0})
    acc = heavy["velocity_smoother"]["ros__parameters"]["max_accel"]
    assert acc[0] < 0.40 and acc[0] == pytest.approx(vs.derived({**vs.DEFAULTS, "mass_kg": 12.0})["max_accel_mps2"], abs=1e-3)


def test_manual_speed_cap_keeps_ratios_adr046():
    """ADR-046: thanh PWM tay = giới hạn tốc độ bánh (100 ≈ 30 rpm); quay tại chỗ 4 bánh cùng |rpm|, cùng hướng."""
    from mecanum_robot.control_logic import MANUAL_BREAKAWAY_PWM_FLOOR, manual_speed_capped_twist
    from mecanum_robot.kinematics import body_to_wheel_rpm
    args = (0.237958, 0.209557, 0.04, 60.0)
    for wz in (-0.9, 0.9):
        t = manual_speed_capped_twist(0.0, 0.0, wz, 100, *args)
        rpm = body_to_wheel_rpm(*t, *args)
        assert [abs(r) for r in rpm] == pytest.approx([30.0] * 4)
        assert all(r * (1 if wz < 0 else -1) * s > 0 for r, s in zip(rpm, (1, -1, 1, -1)))
    assert manual_speed_capped_twist(0.1, 0.0, 0.0, 200, *args) == (0.1, 0.0, 0.0)       # dưới trần ⇒ không đổi
    diag = manual_speed_capped_twist(0.22, 0.22, 0.0, 100, *args)
    assert diag[0] == pytest.approx(diag[1])                                             # chéo giữ hướng
    assert 120 <= MANUAL_BREAKAWAY_PWM_FLOOR <= 140                                      # firmware chỉ nhận 120–140


def test_imu_stamp_mapper_keeps_burst_spacing_adr047():
    """ADR-047: cụm 3 mẫu IMU (đo cách 40 ms) tới CÙNG LÚC vẫn giữ khoảng 40 ms; không vượt giờ nhận; luôn tăng."""
    from mecanum_robot.imu_timestamp_sync import IMU_QOS, StampMapper
    m = StampMapper()
    ms = 1_000_000
    base_src, base_arr = 1_000 * ms, 5_000 * ms                 # đồng hồ lệch 4 s
    assert m.map(base_src, base_arr + 20 * ms) == base_arr + 20 * ms
    burst = [m.map(base_src + k * 40 * ms, base_arr + 200 * ms) for k in (1, 2, 3)]   # tới cùng lúc (Wi-Fi nghẽn)
    assert [b - a for a, b in zip(burst, burst[1:])] == [40 * ms, 40 * ms]
    assert all(b <= base_arr + 200 * ms for b in burst)
    assert m.map(base_src + 60 * ms, base_arr + 210 * ms) > burst[-1]                  # mẫu lẫn thứ tự vẫn tăng
    assert IMU_QOS.depth >= 20


def test_clear_outside_walls_removes_laser_leaks():
    """2026-11-20: tia laser lọt qua khe ra ngoài tường ⇒ Chưa biết; phòng + tường bao + vật trong phòng giữ nguyên."""
    import numpy as np
    from mecanum_robot.map_cleanup import FREE, OCCUPIED, UNKNOWN, clear_outside_walls
    g = np.full((40, 40), UNKNOWN, np.uint8)
    g[5:25, 5:25] = OCCUPIED                     # tường bao
    g[6:24, 6:24] = FREE                         # phòng
    g[12:14, 12:14] = OCCUPIED                   # vật trong phòng
    g[30:38, 2:20] = FREE                        # vệt laser lọt ra ngoài
    g[29, 2:20] = OCCUPIED                       # "tường" giả ngoài
    out, changed = clear_outside_walls(g)
    assert changed == 8 * 18 + 18
    assert (out[30:38, 2:20] == UNKNOWN).all() and (out[29, 2:20] == UNKNOWN).all()
    assert (out[5:25, 5:25] == g[5:25, 5:25]).all()


def test_slam_rviz_hides_3d_layer_and_scan_is_flat_red(tmp_path):
    import types
    import yaml
    from pathlib import Path
    from mecanum_robot.rviz_mode_manager import RvizModeManager
    src = Path(__file__).resolve().parents[1] / "rviz" / "mecanum_mapping.rviz"
    fake = types.SimpleNamespace(temp_config_path=None, show_costmaps=False)

    def displays(mode):
        path = RvizModeManager.make_display_config(fake, str(src), mode)
        fake.temp_config_path = None
        return yaml.safe_load(Path(path).read_text())["Visualization Manager"]["Displays"]
    by_topic = lambda ds, t: next(d for d in ds if (d.get("Topic") or {}).get("Value") == t)
    assert by_topic(displays("map"), "/map_3d/visual_mesh")["Enabled"] is False       # SLAM: không mảng cam
    assert by_topic(displays("map_static"), "/map_3d/visual_mesh")["Enabled"] is False  # ADR-048: lớp 3D đã lưu mặc định tắt
    scan = by_topic(displays("map"), "/scan/visual")
    assert scan["Color Transformer"] == "FlatColor" and scan["Use rainbow"] is False
