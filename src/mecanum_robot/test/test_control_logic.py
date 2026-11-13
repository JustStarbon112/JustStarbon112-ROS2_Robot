import math

import pytest

from mecanum_robot.control_logic import (
    apply_open_loop_floor_deadband,
    direction_has_obstacle,
    direction_is_blocked,
    direction_sensor_indices,
    filter_laser_scan,
    KalmanRangeFilter,
    laser_scan_duration_s,
    subtract_duration_from_stamp,
    fuse_clearances_cm,
    keyboard_motion_angle,
    laser_sector_clearances_cm,
    predictive_stop_distance_cm,
    rpm4_command,
)
from mecanum_robot.kinematics import body_to_wheel_rpm


@pytest.mark.parametrize(
    "keys,angle",
    [
        ({"up"}, 0), ({"right"}, 90), ({"down"}, 180), ({"left"}, 270),
        ({"up", "right"}, 45), ({"down", "right"}, 135),
        ({"down", "left"}, 225), ({"up", "left"}, 315),
    ],
)
def test_keyboard_motion_angle(keys, angle):
    assert keyboard_motion_angle(keys) == pytest.approx(angle)


def test_opposite_keys_cancel_motion():
    assert keyboard_motion_angle({"up", "down"}) is None


def test_diagonal_checks_both_sensors():
    assert direction_sensor_indices(45) == (0, 2)
    assert direction_is_blocked(45, [100, 100, 10, 100], [25, 18, 18, 20])
    assert not direction_is_blocked(45, [100, 100, 100, 100], [25, 18, 18, 20])


def test_missing_direction_sensor_is_fail_safe():
    assert direction_is_blocked(270, [100, None, 100, 100], [25, 18, 18, 20])


def test_manual_precheck_defers_missing_data_to_pi_interlock():
    assert not direction_has_obstacle(180, [100, 100, 100, None], [25, 18, 18, 20])
    assert direction_has_obstacle(180, [100, 100, 100, 10], [25, 18, 18, 20])


def test_laser_sectors_follow_ros_angle_convention():
    # Eight rays: 0=front, +90=left, +/-180=rear, -90=right.
    ranges = [0.4, 5.0, 0.6, 5.0, 0.8, 5.0, 0.7, 5.0]
    result = laser_sector_clearances_cm(
        ranges, -3.141592653589793, 3.141592653589793 / 4.0, 0.05, 5.0,
        half_width_deg=1.0, min_points=1,
    )
    assert result == pytest.approx((62.0, 57.0, 47.0, 22.0))


def test_lidar_yaw_offset_rotates_measured_sectors_with_sensor_frame():
    # A 180-degree extrinsic offset means the driver's +X ray points to the
    # robot rear, while its rear ray points to the robot front.
    result = laser_sector_clearances_cm(
        [0.4, 5.0, 0.6, 5.0, 0.8, 5.0, 0.7, 5.0],
        -3.141592653589793, 3.141592653589793 / 4.0, 0.05, 5.0,
        half_width_deg=1.0, min_points=1, angle_offset_rad=3.141592653589793,
    )
    assert result == pytest.approx((22.0, 47.0, 57.0, 62.0))


def test_laser_uses_third_hit_to_reject_single_ray_noise():
    result = laser_sector_clearances_cm(
        [0.05, 1.0, 1.1, 1.2, 5.0], -0.2, 0.1, 0.02, 5.0,
        half_width_deg=20.0, min_points=3,
    )
    assert result[0] == pytest.approx(92.0)


def test_fuse_clearances_uses_nearest_available_source():
    assert fuse_clearances_cm([50, None, 40, None], [30, 60, None, None]) == (30, 60, 40, None)


def test_predictive_stop_adds_encoder_based_braking_margin():
    assert predictive_stop_distance_cm(25, 0) == pytest.approx(25)
    # 0.4 m/s: 4.8 cm reaction + 8 cm braking.
    assert predictive_stop_distance_cm(25, 0.4) == pytest.approx(37.8)


def test_rpm4_command_applies_per_wheel_polarity():
    command = rpm4_command([10.0, -20.0, 30.0, -40.0], [1, -1, 1, 1])
    assert command == "RPM4,10.00,20.00,30.00,-40.00"


def test_rpm4_command_identity_polarity_passthrough():
    command = rpm4_command([-5.5, 6.25, 0.0, 12.0], [1, 1, 1, 1])
    assert command == "RPM4,-5.50,6.25,0.00,12.00"


def test_rpm4_command_rejects_wrong_length():
    assert rpm4_command([1.0, 2.0, 3.0], [1, 1, 1, 1]) is None
    assert rpm4_command([1.0, 2.0, 3.0, 4.0], [1, 1]) is None


def test_rpm4_command_rejects_invalid_polarity():
    assert rpm4_command([1.0] * 4, [1, 0, 1, 1]) is None
    assert rpm4_command([1.0] * 4, [1, 2, 1, 1]) is None


def test_rpm4_command_rejects_non_finite_samples():
    assert rpm4_command([float("nan"), 1.0, 1.0, 1.0], [1, 1, 1, 1]) is None
    assert rpm4_command([float("inf"), 1.0, 1.0, 1.0], [1, 1, 1, 1]) is None
    assert rpm4_command(["x", 1.0, 1.0, 1.0], [1, 1, 1, 1]) is None


def test_open_loop_floor_deadband_zeros_sub_floor_targets():
    # 60 RPM motors -> the firmware PWM-100 floor sits at 23.53 RPM.
    floor_rpm = 100.0 / 255.0 * 60.0
    assert apply_open_loop_floor_deadband([0.0, 9.5, -9.5, 23.0], 60.0) == [
        0.0, 0.0, 0.0, 0.0,
    ]
    # At or above the floor the command passes through untouched.
    assert apply_open_loop_floor_deadband(
        [floor_rpm, -floor_rpm, 24.0, 60.0], 60.0
    ) == pytest.approx([floor_rpm, -floor_rpm, 24.0, 60.0])


def test_open_loop_floor_deadband_keeps_dashboard_slider_minimum():
    # The GUI pad's slowest slider position is PWM 100 == exactly the floor
    # equivalent in RPM, so minimum-speed driving must survive the deadband.
    min_speed_rpm = 100.0 / 255.0 * 60.0
    cleaned = apply_open_loop_floor_deadband([min_speed_rpm] * 4, 60.0)
    assert cleaned == pytest.approx([min_speed_rpm] * 4)


def test_open_loop_floor_deadband_cleans_teleop_diagonal_residual():
    # Forward + strafe-right (ROS vy < 0) with the shipped scales. FL/RR are
    # the active forward-right diagonal (robot log 2026-11-14: vx 0.168,
    # vy -0.185 -> FL/FR/RL/RR 60/-2.9/-2.9/60) while FR/RL only carry the
    # small residual that the firmware floor used to spin up to ~44 RPM.
    rpm = body_to_wheel_rpm(0.22, -0.16, 0.0, 0.237958, 0.209557, 0.04, 60.0)
    assert rpm[0] > 50.0 and rpm[3] > 50.0          # active pair keeps full speed
    assert 0.0 < rpm[1] < 23.5 and 0.0 < rpm[2] < 23.5  # residual before fix
    cleaned = apply_open_loop_floor_deadband(rpm, 60.0)
    assert cleaned[0] == pytest.approx(rpm[0])
    assert cleaned[3] == pytest.approx(rpm[3])
    assert cleaned[1] == 0.0 and cleaned[2] == 0.0


def test_open_loop_floor_deadband_tolerates_bad_input():
    assert apply_open_loop_floor_deadband([1.0] * 4, "oops") == [1.0] * 4
    assert apply_open_loop_floor_deadband([1.0] * 4, float("nan")) == [1.0] * 4
    assert apply_open_loop_floor_deadband(["x", 60.0, 1.0, 2.0], 60.0)[0] == "x"


def test_filter_laser_scan_removes_isolated_spike():
    # A single short return in the middle of free space would become a
    # phantom obstacle for the mapper.
    ranges = [3.0, 3.0, 3.0, 0.4, 3.0, 3.0, 3.0]
    cleaned = filter_laser_scan(ranges, -1.5, 0.1, 0.05, 16.0)
    assert math.isnan(cleaned[3])               # spike marked as "no return"
    assert cleaned[0] == pytest.approx(3.0)     # the rest is untouched


def test_filter_laser_scan_keeps_a_real_edge():
    # A step (a wall corner) is not a spike: both sides of the step stay.
    ranges = [3.0, 3.0, 0.5, 0.5, 0.5, 3.0, 3.0]
    cleaned = filter_laser_scan(ranges, -1.5, 0.1, 0.05, 16.0)
    assert cleaned[2] == pytest.approx(0.5)
    assert cleaned[4] == pytest.approx(0.5)


def test_filter_laser_scan_keeps_the_ros_no_return_markers():
    # NaN and infinity are the ROS 2 way of saying "nothing was measured";
    # both the costmap and the SLAM back end understand them, so they must
    # survive the filter untouched.
    ranges = [float("nan"), 2.0, float("inf"), 2.0]
    cleaned = filter_laser_scan(ranges, -1.5, 0.1, 0.05, 16.0)
    assert math.isnan(cleaned[0])
    assert math.isinf(cleaned[2])
    assert cleaned[1] == pytest.approx(2.0)
    assert cleaned[3] == pytest.approx(2.0)


def test_filter_laser_scan_corrects_out_of_range_values():
    # A finite value outside the sensor range is meaningless; the maximum
    # range is the standard "nothing there" for a finite reading.
    ranges = [-1.0, 999.0, 2.0]
    cleaned = filter_laser_scan(ranges, -1.5, 0.1, 0.05, 16.0)
    assert cleaned[0] == 16.0
    assert cleaned[1] == 16.0
    assert cleaned[2] == pytest.approx(2.0)


def test_filter_laser_scan_keeps_length_and_handles_empty():
    assert filter_laser_scan([], 0.0, 0.01, 0.05, 16.0) == []
    ranges = [1.0] * 720
    assert len(filter_laser_scan(ranges, -3.14, 0.0087, 0.05, 16.0)) == 720


def test_kalman_range_filter_smooths_small_frame_to_frame_noise():
    scan_filter = KalmanRangeFilter(
        process_variance=0.02, measurement_variance=0.01,
        innovation_gate_m=0.30, reset_after_s=0.5,
    )
    assert scan_filter.update([2.0], 0.05, 16.0, now=1.0) == pytest.approx([2.0])
    filtered = scan_filter.update([2.10], 0.05, 16.0, now=1.2)
    assert 2.0 < filtered[0] < 2.10


def test_kalman_range_filter_resets_at_edges_and_no_return():
    scan_filter = KalmanRangeFilter()
    scan_filter.update([1.0], 0.05, 16.0, now=1.0)
    # A real edge must not be averaged into the old surface.
    assert scan_filter.update([2.0], 0.05, 16.0, now=1.2) == pytest.approx([2.0])
    # No-return markers pass through and clear history for that beam.
    assert math.isinf(scan_filter.update([float("inf")], 0.05, 16.0, now=1.4)[0])
    assert scan_filter.update([3.0], 0.05, 16.0, now=1.6) == pytest.approx([3.0])


def test_kalman_range_filter_resets_after_scan_gap_or_geometry_change():
    scan_filter = KalmanRangeFilter()
    scan_filter.update([1.0], 0.05, 16.0, now=1.0, geometry=(1, -1.0, 0.01))
    # Angle metadata changes reset history even when the ray count is stable.
    assert scan_filter.update(
        [2.0], 0.05, 16.0, now=1.2, geometry=(1, -0.5, 0.01)
    ) == pytest.approx([2.0])
    scan_filter.update([2.1], 0.05, 16.0, now=1.3, geometry=(1, -0.5, 0.01))
    # A long dropout must not leave stale ranges in the new scan.
    assert scan_filter.update(
        [4.0], 0.05, 16.0, now=2.0, geometry=(1, -0.5, 0.01)
    ) == pytest.approx([4.0])


def test_laser_scan_duration_uses_decimated_beam_timing():
    # Pi scan_throttle doubles time_increment when it keeps every second ray.
    assert laser_scan_duration_s(0.000275, 360) == pytest.approx(0.098725)
    assert laser_scan_duration_s(0.0, 360) == 0.0
    assert laser_scan_duration_s(float("nan"), 360) == 0.0
    assert laser_scan_duration_s(0.001, 1) == 0.0


def test_laser_scan_stamp_is_backdated_to_first_ray():
    assert subtract_duration_from_stamp(10, 50_000_000, 0.1) == (9, 950_000_000)
    assert subtract_duration_from_stamp(10, 50_000_000, 0.0) == (10, 50_000_000)
    # Never manufacture a zero/negative ROS timestamp during startup.
    assert subtract_duration_from_stamp(0, 50_000_000, 0.1) == (0, 50_000_000)


# --- Nav2 low-speed boost (ADR-016) -------------------------------------------
from mecanum_robot.control_logic import nav_low_speed_boost_factor  # noqa: E402


def test_nav_boost_lifts_slow_command_to_min_wheel_rpm_not_old_28_rpm():
    # 0.03 m/s forward -> ~7.2 RPM per wheel; lifted to 16 RPM (old code: 28.2).
    peak = 0.03 / (2 * math.pi * 0.04) * 60
    factor = nav_low_speed_boost_factor(peak, 16.0, 0.03, 0.0, 0.25, 1.1)
    assert factor * peak == pytest.approx(16.0)
    assert factor * 0.03 == pytest.approx(16.0 * 2 * math.pi * 0.04 / 60)


def test_nav_boost_leaves_commands_at_or_above_floor_unchanged():
    assert nav_low_speed_boost_factor(16.0, 16.0, 0.067, 0.0, 0.25, 1.1) == 1.0
    assert nav_low_speed_boost_factor(40.0, 16.0, 0.17, 0.0, 0.25, 1.1) == 1.0


def test_nav_boost_ignores_near_zero_and_can_be_disabled():
    assert nav_low_speed_boost_factor(0.5, 16.0, 0.002, 0.0, 0.25, 1.1) == 1.0
    assert nav_low_speed_boost_factor(7.0, 0.0, 0.03, 0.0, 0.25, 1.1) == 1.0


def test_nav_boost_never_exceeds_nav_limits():
    # Pure rotation 0.1 rad/s with a tiny wheel speed: rotation limit 0.12 caps it.
    factor = nav_low_speed_boost_factor(5.0, 16.0, 0.0, 0.1, 0.25, 0.12)
    assert factor == pytest.approx(1.2)
    factor = nav_low_speed_boost_factor(5.0, 16.0, 0.2, 0.0, 0.22, 1.1)
    assert factor == pytest.approx(1.1)
