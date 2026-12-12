"""ADR-025: robot mecanum qua khe hẹp — tham số Nav2 đồng bộ, không Spin recovery, công cụ kiểm khe."""
from pathlib import Path

import numpy as np
import pytest
import yaml

PKG = Path(__file__).resolve().parents[1]
PARAMS = yaml.safe_load((PKG / "config" / "nav2_params.yaml").read_text())


def _costmap(name):
    return PARAMS[name][name]["ros__parameters"]


def test_footprint_is_chassis_plus_1cm_and_same_everywhere():
    """Thân 0.36 × 0.26 m + 1 cm/bên; global và local giống hệt (lề cũ 2 cm cộng MPPI 8 cm = 10 cm/bên)."""
    local, glob = _costmap("local_costmap"), _costmap("global_costmap")
    assert local["footprint"] == glob["footprint"]
    pts = np.array(yaml.safe_load(local["footprint"]), dtype=float)
    assert np.abs(pts[:, 0]).max() == pytest.approx(0.19) and np.abs(pts[:, 1]).max() == pytest.approx(0.14)


def test_inflation_thin_and_synced_with_mppi():
    critic = PARAMS["controller_server"]["ros__parameters"]["FollowPath"]["ObstaclesCritic"]
    for name in ("local_costmap", "global_costmap"):
        layer = _costmap(name)["inflation_layer"]
        # 2026-11-22: bộ đối chiếu Ảnh 1 (debug_out/iter_3_*), giữ footprint vật lý 0.14 m.
        assert layer["inflation_radius"] == critic["inflation_radius"] == pytest.approx(0.34)
        assert layer["cost_scaling_factor"] == critic["cost_scaling_factor"] == pytest.approx(10.0)
    # bán kính inflation ≥ bán kính ngoại tiếp footprint (√(0.19² + 0.14²) ≈ 0.236 m)
    assert critic["inflation_radius"] >= (0.19 ** 2 + 0.14 ** 2) ** 0.5


def test_mppi_holonomic_and_small_margin():
    fp = PARAMS["controller_server"]["ros__parameters"]["FollowPath"]
    assert fp["motion_model"] == "Omni"
    assert fp["ObstaclesCritic"]["collision_margin_distance"] == pytest.approx(0.03)
    assert fp["ObstaclesCritic"]["consider_footprint"] is True       # va chạm vẫn kiểm theo toàn footprint
    assert fp["PathAngleCritic"]["forward_preference"] is True          # ADR-050: đi theo đầu xe
    assert fp["PreferForwardCritic"]["enabled"] is True             # ADR-050
    assert fp["PathAlignCritic"]["use_path_orientations"] is False
    assert PARAMS["planner_server"]["ros__parameters"]["GridBased.cost_travel_multiplier"] == pytest.approx(1.0)


@pytest.mark.parametrize("name", ["mecanum_navigate_to_pose.xml", "mecanum_navigate_through_poses.xml"])
def test_recovery_has_no_spin(name):
    text = (PKG / "behavior_trees" / name).read_text()
    assert "<Spin" not in text
    recovery = text[text.index('<RoundRobin name="RecoveryActions">'):]
    order = [recovery.index(tag) for tag in ("ClearLocalCostmap-Recovery", "<Wait", "<BackUp")]
    assert order == sorted(order) and "ClearGlobalCostmap-Recovery" in recovery


def test_camera_voxel_ignores_floor_noise():
    from mecanum_robot.nav2_camera_3d import VOXEL_LAYER
    assert VOXEL_LAYER["mark_threshold"] >= 1
    assert VOXEL_LAYER["camera"]["min_obstacle_height"] >= 0.08


def _gap_map(gap_m, res=0.0125):
    """Hai khối vật cản cách nhau ``gap_m`` giữa phòng trống (lớp: 0 trống, 2 vật cản)."""
    h, w = 160, 200
    c = np.zeros((h, w), np.uint8)
    c[0, :] = c[-1, :] = 2
    c[:, 0] = c[:, -1] = 2
    gap = int(round(gap_m / res))
    mid = w // 2
    c[60:100, 20:mid - gap // 2] = 2
    c[60:100, mid + (gap - gap // 2):w - 20] = 2
    return c, res


@pytest.mark.parametrize("gap_m,old_ok,new_ok", [(0.45, False, True), (0.40, False, True), (0.30, False, False)])
def test_corridor_check_verdicts(gap_m, old_ok, new_ok):
    from mecanum_robot.corridor_check import RobotClearance, bottlenecks, footprint_clearance, verdict
    classes, res = _gap_map(gap_m)
    found = bottlenecks(classes, res, max_width_m=0.6)
    widths = [w for _r, _c, w in found]
    assert widths and min(abs(w - gap_m) for w in widths) < 0.03
    width = min(widths, key=lambda w: abs(w - gap_m))
    old = RobotClearance(inscribed_m=0.15, half_width_m=0.15, margin_m=0.08)
    new = footprint_clearance(yaml.safe_load(_costmap("local_costmap")["footprint"]),
                              PARAMS["controller_server"]["ros__parameters"]["FollowPath"]["ObstaclesCritic"][
                                  "collision_margin_distance"])
    assert all(verdict(width, old)) is old_ok
    assert all(verdict(width, new)) is new_ok


def test_mppi_critic_keys_are_the_ones_humble_reads():
    """Log 23:20: TwirlingCritic dùng mặc định 10 vì khóa ``twirling_cost_weight`` không tồn tại trong MPPI Humble."""
    fp = PARAMS["controller_server"]["ros__parameters"]["FollowPath"]
    twirl = fp["TwirlingCritic"]
    assert twirl["cost_weight"] == pytest.approx(4.0) and twirl["cost_power"] == 1
    for critic in fp["critics"]:
        assert not any(key.startswith("twirling_") for key in fp.get(critic, {})), critic


def test_imu_delta_warning_threshold():
    from mecanum_robot.imu_timestamp_sync import delta_needs_warning
    assert not delta_needs_warning(-0.118)          # lệch bình thường giữa hai lần NTP poll
    assert delta_needs_warning(0.30) and delta_needs_warning(-0.40)
    assert not delta_needs_warning(float("nan"))
