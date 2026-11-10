from mecanum_robot.control_logic import (
    controller_telemetry_is_fresh,
    merge_gateway_status,
    synthesize_links_from_raw,
)


def test_controller_telemetry_fresh_only_after_first_frame():
    # Nothing received yet -> the Pi's raw topics must be used.
    assert not controller_telemetry_is_fresh(0.0, 100.0)
    assert controller_telemetry_is_fresh(100.0, 100.5)
    assert not controller_telemetry_is_fresh(100.0, 103.0)


def test_merge_keeps_pi_hardware_links_when_controller_is_live():
    merged = merge_gateway_status(
        {
            "esp32_connected": True,
            "esp32_age_s": 0.10,
            "stm32_connected": True,
            "stm32_age_s": 0.20,
        },
        10.0,
        {"src": "laptop_controller", "mode": "MANUAL", "esp32_age_s": 0.30},
        10.1,
        10.2,
    )
    # The controller adds the laptop-only fields...
    assert merged["mode"] == "MANUAL"
    assert merged["src"] == "laptop_controller"
    # ...and it is now the authority for the serial links too: it measures the
    # age of the last raw frame HERE, on the laptop.  The Pi's copy only says
    # "the serial port is open" and travels over the same congested Wi-Fi
    # tunnel as the telemetry, so it can be seconds stale while the boards are
    # in fact streaming normally.  Letting the Pi win was what made the
    # ESP32/STM32 indicator flap between ONLINE and OFFLINE.
    assert merged["esp32_age_s"] == 0.30


def test_merge_falls_back_to_pi_when_machine1_never_seen():
    merged = merge_gateway_status(
        {"esp32_connected": True, "esp32_age_s": 0.05, "stm32_connected": False},
        10.0,
        {},
        0.0,
        10.2,
    )
    assert merged["esp32_connected"] is True
    assert merged["esp32_age_s"] == 0.05
    assert merged["stm32_connected"] is False


def test_merge_drops_stale_sources():
    assert merge_gateway_status(
        {"esp32_connected": True}, 1.0, {"mode": "AUTO"}, 1.0, 10.0
    ) == {}


def test_synthesize_links_uses_raw_frames_when_status_missing():
    # Dashboard read raw frames recently but /robot/hardware/status went quiet.
    merged = synthesize_links_from_raw({}, {"esp32": 10.05, "stm32": 6.5}, now=10.2)
    assert merged["esp32_connected"] is True
    assert abs(merged["esp32_age_s"] - 0.15) < 1e-6
    # STM32 frame is older than the 3.0 s window -> must NOT be faked online.
    assert "stm32_connected" not in merged


def test_synthesize_links_never_overwrites_gateway():
    # A raw frame that just arrived HERE is the strongest evidence that the
    # board is talking to us, so it wins over any relayed value.  The old
    # behaviour (never overwrite) kept a stale "connected: False" and the
    # dashboard showed OFFLINE even though frames were arriving normally.
    merged = synthesize_links_from_raw(
        {"esp32_connected": False, "esp32_age_s": 5.0},
        {"esp32": 10.0},
        now=10.2,
    )
    assert merged["esp32_connected"] is True
    assert abs(merged["esp32_age_s"] - 0.2) < 1e-6


def test_synthesize_links_keeps_merged_when_no_raw_frame_arrived():
    # No raw frame at all -> the merged values stay untouched, so a machine
    # that only sees the Pi's status still shows something sensible.
    merged = synthesize_links_from_raw(
        {"esp32_connected": True, "esp32_age_s": 0.10},
        {},
        now=10.2,
    )
    assert merged["esp32_connected"] is True
    assert merged["esp32_age_s"] == 0.10


def test_synthesize_links_ignores_missing_raw():
    assert synthesize_links_from_raw({}, {}, now=10.2) == {}
    assert synthesize_links_from_raw({}, {"esp32": 0.0, "stm32": None}, now=10.2) == {}
