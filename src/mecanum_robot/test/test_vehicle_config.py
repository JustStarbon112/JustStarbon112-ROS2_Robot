from mecanum_robot.config import VehicleConfig


def test_gearbox_spec_and_measured_encoder_cpr_are_distinct():
    vehicle = VehicleConfig()

    assert vehicle.encoder_ppr_motor == 11.0
    assert vehicle.gear_ratio == 103.0
    assert vehicle.nominal_counts_per_wheel_rev == 11.0 * 103.0
    # Per-wheel calibration from three 2.00 m runs (2026-10-24).
    assert vehicle.encoder_counts_per_wheel_rev == (1048.4, 1076.1, 1096.0, 1048.0)
