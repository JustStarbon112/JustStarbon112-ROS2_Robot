import pytest

from mecanum_robot.joy_udp_bridge import (
    LINUX_BUTTON_ORDER,
    WINDOWS_BUTTON_BITS,
    host_payload_to_joy,
    pov_to_axes,
)


def test_linux_button_order_matches_kernel_layout():
    # The order config/gamepad.yaml (enable_button=4, turbo_button=5) assumes.
    assert LINUX_BUTTON_ORDER[4] == "l1"
    assert LINUX_BUTTON_ORDER[5] == "r1"
    assert LINUX_BUTTON_ORDER[:4] == ("cross", "circle", "triangle", "square")


def test_windows_bit_permutation_only_touches_face_buttons():
    # Shoulder/stick/PS bits must stay put so L1=4 and R1=5 survive.
    assert WINDOWS_BUTTON_BITS[4:] == (4, 5, 6, 7, 8, 9, 10, 11, 12)
    assert WINDOWS_BUTTON_BITS[:4] == (1, 2, 3, 0)


@pytest.mark.parametrize(
    "pov,expected",
    [
        (65535, (0.0, 0.0)),   # centered
        (-1, (0.0, 0.0)),      # missing
        (0, (0.0, -1.0)),      # up
        (9000, (1.0, 0.0)),    # right
        (18000, (0.0, 1.0)),   # down
        (27000, (-1.0, 0.0)),  # left
        (4500, (1.0, -1.0)),   # up-right
        (22500, (-1.0, 1.0)),  # down-left
    ],
)
def test_pov_to_axes(pov, expected):
    assert pov_to_axes(pov) == expected


def test_host_payload_maps_axes_into_kernel_order():
    payload = {"axes": [0.5, -0.5, 0.25, -0.25, 0.0, 0.0], "buttons": [], "pov": 65535}
    axes, buttons = host_payload_to_joy(payload)
    # LX, LY, L2, RX, RY, R2, DX, DY
    assert axes == [0.5, -0.5, 0.0, 0.25, -0.25, 0.0, 0.0, 0.0]
    assert len(buttons) == len(LINUX_BUTTON_ORDER)


def test_host_payload_permutes_face_buttons_and_keeps_shoulders():
    # Windows bits: 0=Square 1=Cross 2=Circle 3=Triangle 4=L1 5=R1 12=PS
    raw = [0] * 14
    for bit in (0, 1, 2, 3, 4, 5, 12):
        raw[bit] = 1
    _axes, buttons = host_payload_to_joy({"axes": [0] * 6, "buttons": raw, "pov": 65535})
    # Linux order: 0 Cross, 1 Circle, 2 Triangle, 3 Square, 4 L1, 5 R1, 12 PS
    assert buttons[0] == 1 and buttons[1] == 1 and buttons[2] == 1 and buttons[3] == 1
    assert buttons[4] == 1 and buttons[5] == 1 and buttons[12] == 1
    assert buttons[6] == 0 and buttons[7] == 0


def test_host_payload_clamps_and_tolerates_missing_fields():
    axes, buttons = host_payload_to_joy({"axes": [5.0, -5.0, "x", None]})
    assert axes[0] == 1.0
    assert axes[1] == -1.0
    assert axes[2] == 0.0
    assert axes[3] == 0.0
    assert buttons == [0] * len(LINUX_BUTTON_ORDER)


def test_host_payload_empty_is_neutral():
    axes, buttons = host_payload_to_joy({})
    assert axes == [0.0] * 8
    assert buttons == [0] * len(LINUX_BUTTON_ORDER)


def test_host_payload_pov_lands_on_dx_dy():
    axes, _buttons = host_payload_to_joy({"axes": [0] * 6, "pov": 9000})
    assert axes[6] == 1.0 and axes[7] == 0.0
