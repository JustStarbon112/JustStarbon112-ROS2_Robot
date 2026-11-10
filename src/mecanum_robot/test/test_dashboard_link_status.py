from mecanum_robot.control_logic import serial_link_is_fresh


def test_open_serial_without_telemetry_is_not_online():
    assert not serial_link_is_fresh(
        {"esp32_connected": True, "esp32_age_s": None}, "esp32"
    )


def test_link_requires_recent_received_frame():
    assert serial_link_is_fresh(
        {"esp32_connected": True, "esp32_age_s": 0.12}, "esp32"
    )
    # STM32 sends at 2 Hz and the tunnel adds Wi-Fi jitter, so a 1-2 s gap is
    # normal and must not flip the indicator.  Only a real silence is OFFLINE.
    assert serial_link_is_fresh(
        {"esp32_connected": True, "esp32_age_s": 1.2}, "esp32"
    )
    assert not serial_link_is_fresh(
        {"esp32_connected": True, "esp32_age_s": 3.5}, "esp32"
    )
    assert not serial_link_is_fresh(
        {"esp32_connected": False, "esp32_age_s": 0.01}, "esp32"
    )
