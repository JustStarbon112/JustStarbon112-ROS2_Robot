from mecanum_robot.encoder_timing import encoder_sample_interval


def test_uses_firmware_sample_timestamp():
    previous = {"encoder_sample_seq": 12, "encoder_sample_ms": 1000}
    current = {"encoder_sample_seq": 14, "encoder_sample_ms": 1129}
    assert encoder_sample_interval(previous, current, 0.0642) == 0.129


def test_firmware_millis_rollover_is_handled():
    previous = {"encoder_sample_seq": 20, "encoder_sample_ms": 0xFFFFFFF0}
    current = {"encoder_sample_seq": 21, "encoder_sample_ms": 24}
    assert encoder_sample_interval(previous, current, 0.0642) == 0.04


def test_old_firmware_uses_gateway_sequence_for_dropped_frames():
    previous = {"bridge_seq": 40}
    current = {"bridge_seq": 43}
    assert abs(encoder_sample_interval(previous, current, 0.0642) - 0.1926) < 1e-9


def test_unsequenced_old_gateway_keeps_calibrated_fallback():
    assert encoder_sample_interval({}, {}, 0.0642) == 0.0642


def test_sequence_reset_or_implausible_gap_requires_rebaseline():
    assert encoder_sample_interval({"bridge_seq": 100}, {"bridge_seq": 0}, 0.0642) is None
    assert encoder_sample_interval({"bridge_seq": 1}, {"bridge_seq": 40}, 0.0642) is None


def test_zero_or_excessive_firmware_sample_interval_is_rejected():
    assert encoder_sample_interval(
        {"encoder_sample_seq": 1, "encoder_sample_ms": 100},
        {"encoder_sample_seq": 2, "encoder_sample_ms": 100},
        0.0642,
    ) is None
    assert encoder_sample_interval(
        {"encoder_sample_seq": 1, "encoder_sample_ms": 100},
        {"encoder_sample_seq": 20, "encoder_sample_ms": 1200},
        0.0642,
    ) is None
