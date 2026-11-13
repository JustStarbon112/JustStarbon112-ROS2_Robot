"""Tests for the DualShock 4 -> Mecanum twist mapping helpers.

Layout (2026-10-24): left stick = 360° mecanum (Y forward/back, X strafe,
diagonals by combining both on the same stick), right stick = normal rubber-
wheel robot (Y forward/back second channel, X rotate left/right, no strafe),
L1 + R2 = turn around on the spot.
"""

import math

from mecanum_robot.control_logic import gamepad_deadzone, gamepad_mecanum_twist

# Axis indices of the Linux hid-playstation layout the config assumes.
# Stick X grows to the RIGHT and stick Y grows DOWNWARD (raw DS4 convention);
# verified on the robot 2026-11-14: left stick right -> robot strafes right.
LX, LY, L2, RX, RY, R2, DX, DY = range(8)

# The left stick is one 360-degree vector clamped to the unit circle, so a
# full corner push (|x| = |y| = 1) gives sqrt(0.5) of the speed per axis.
DIAG = 0.22 * math.sqrt(0.5)


def _buttons(*pressed):
    buttons = [0] * 13
    for index in pressed:
        buttons[index] = 1
    return buttons


def _axes(**kwargs):
    """Build a Joy-axes list; keyword names are LX/LY/RX/RY..."""
    axes = [0.0] * 8
    for name, value in kwargs.items():
        axes[{"LX": LX, "LY": LY, "RX": RX, "RY": RY}[name]] = value
    return axes


def test_deadzone_blocks_small_drift_and_rescales():
    assert gamepad_deadzone(0.0, 0.08) == 0.0
    assert gamepad_deadzone(0.05, 0.08) == 0.0
    assert gamepad_deadzone(-0.05, 0.08) == 0.0
    assert gamepad_deadzone(1.0, 0.08) == 1.0
    assert gamepad_deadzone(-1.0, 0.08) == -1.0
    # Just outside the deadzone the response restarts from ~0, not from 0.08.
    assert 0.0 < gamepad_deadzone(0.09, 0.08) < 0.05


def test_deadman_button_is_required():
    assert gamepad_mecanum_twist(_axes(LY=-1.0), _buttons()) is None


def test_left_stick_y_is_forward_backward():
    vx, vy, wz = gamepad_mecanum_twist(_axes(LY=-1.0), _buttons(4))
    assert math.isclose(vx, 0.22, abs_tol=1e-9)
    assert math.isclose(vy, 0.0, abs_tol=1e-9)
    assert math.isclose(wz, 0.0, abs_tol=1e-9)

    vx, vy, wz = gamepad_mecanum_twist(_axes(LY=1.0), _buttons(4))
    assert math.isclose(vx, -0.22, abs_tol=1e-9)


def test_left_stick_x_strafes():
    vx, vy, wz = gamepad_mecanum_twist(_axes(LX=1.0), _buttons(4))
    assert math.isclose(vx, 0.0, abs_tol=1e-9)
    assert math.isclose(vy, -0.22, abs_tol=1e-9)  # stick right = strafe right = -y
    assert math.isclose(wz, 0.0, abs_tol=1e-9)
    _, vy, _ = gamepad_mecanum_twist(_axes(LX=-1.0), _buttons(4))
    assert math.isclose(vy, 0.22, abs_tol=1e-9)   # stick left = +y


def test_right_stick_x_rotates_and_never_strafes():
    # The right stick is a normal rubber-wheel controller: X rotates the
    # robot, it never strafes.
    vx, vy, wz = gamepad_mecanum_twist(_axes(RX=1.0), _buttons(4))
    assert math.isclose(vx, 0.0, abs_tol=1e-9)
    assert math.isclose(vy, 0.0, abs_tol=1e-9)
    assert math.isclose(wz, -0.90, abs_tol=1e-9)   # stick right -> clockwise

    vx, vy, wz = gamepad_mecanum_twist(_axes(RX=-1.0), _buttons(4))
    assert math.isclose(vy, 0.0, abs_tol=1e-9)
    assert math.isclose(wz, 0.90, abs_tol=1e-9)    # stick left -> counter-clockwise


def test_right_stick_y_is_second_forward_channel():
    vx, vy, wz = gamepad_mecanum_twist(_axes(RY=-1.0), _buttons(4))
    assert math.isclose(vx, 0.22, abs_tol=1e-9)
    assert math.isclose(vy, 0.0, abs_tol=1e-9)


def test_left_stick_drives_diagonals_alone():
    # Forward-right diagonal: left stick up + right (positive X).
    vx, vy, wz = gamepad_mecanum_twist(_axes(LY=-1.0, LX=1.0), _buttons(4))
    assert math.isclose(vx, DIAG, abs_tol=1e-9)
    assert math.isclose(vy, -DIAG, abs_tol=1e-9)

    # Backward-left diagonal: left stick down + left (negative X).
    vx, vy, wz = gamepad_mecanum_twist(_axes(LY=1.0, LX=-1.0), _buttons(4))
    assert math.isclose(vx, -DIAG, abs_tol=1e-9)
    assert math.isclose(vy, DIAG, abs_tol=1e-9)

    # Backward-right diagonal: left stick down + right.
    vx, vy, wz = gamepad_mecanum_twist(_axes(LY=1.0, LX=1.0), _buttons(4))
    assert math.isclose(vx, -DIAG, abs_tol=1e-9)
    assert math.isclose(vy, -DIAG, abs_tol=1e-9)

    # Forward-left diagonal: left stick up + left.
    vx, vy, wz = gamepad_mecanum_twist(_axes(LY=-1.0, LX=-1.0), _buttons(4))
    assert math.isclose(vx, DIAG, abs_tol=1e-9)
    assert math.isclose(vy, DIAG, abs_tol=1e-9)


def test_right_stick_drives_forward_and_turns_like_a_rubber_wheel_robot():
    # Right stick up + right: drive forward while turning right.  No strafe.
    vx, vy, wz = gamepad_mecanum_twist(_axes(RY=-1.0, RX=1.0), _buttons(4))
    assert math.isclose(vx, 0.22, abs_tol=1e-9)
    assert math.isclose(vy, 0.0, abs_tol=1e-9)
    assert math.isclose(wz, -0.90, abs_tol=1e-9)


def test_both_sticks_forward_sum_is_clamped_to_one_stick():
    # Driving forward with BOTH Y axes must not double the speed ceiling.
    vx, _, _ = gamepad_mecanum_twist(_axes(LY=-1.0, RY=-1.0), _buttons(4))
    assert math.isclose(vx, 0.22, abs_tol=1e-9)

    # Half + half still adds up naturally within the clamp (each channel is
    # deadzone-rescaled first, then summed in stick space).
    expected = ((0.5 - 0.08) / 0.92 + (0.3 - 0.08) / 0.92) * 0.22
    vx, _, _ = gamepad_mecanum_twist(_axes(LY=-0.5, RY=-0.3), _buttons(4))
    assert math.isclose(vx, expected, abs_tol=1e-9)


def test_left_translates_and_right_rotates_at_the_same_time():
    # Left stick forward+strafe, right stick left = rotate CCW.  The two
    # sticks are independent: the right one never adds a strafe.
    vx, vy, wz = gamepad_mecanum_twist(_axes(LY=-1.0, LX=1.0, RX=-1.0), _buttons(4))
    assert math.isclose(vx, DIAG, abs_tol=1e-9)
    assert math.isclose(vy, -DIAG, abs_tol=1e-9)
    assert math.isclose(wz, 0.90, abs_tol=1e-9)


def test_turbo_scales_all_axes():
    vx, vy, wz = gamepad_mecanum_twist(_axes(LY=-1.0, LX=1.0, RX=1.0), _buttons(4, 5))
    assert math.isclose(vx, DIAG * 1.6, abs_tol=1e-9)
    assert math.isclose(vy, -DIAG * 1.6, abs_tol=1e-9)
    assert math.isclose(wz, -0.90 * 1.6, abs_tol=1e-9)


def test_short_axis_list_is_tolerated():
    # A joy message missing the yaw/aux axes must not raise; read as zero.
    vx, vy, wz = gamepad_mecanum_twist([0.0, -1.0], _buttons(4))
    assert math.isclose(vx, 0.22, abs_tol=1e-9)
    assert math.isclose(vy, 0.0, abs_tol=1e-9)
    assert math.isclose(wz, 0.0, abs_tol=1e-9)


def test_right_stick_rotates_in_place():
    # A normal rubber-wheel robot turns on the spot when only the steering
    # stick is pushed; there is no translation while doing so.
    vx, vy, wz = gamepad_mecanum_twist(_axes(RX=1.0), _buttons(4))
    assert math.isclose(vx, 0.0, abs_tol=1e-9)
    assert math.isclose(vy, 0.0, abs_tol=1e-9)
    assert wz < 0.0


def test_turn_around_requires_l1_and_r2():
    # R2 alone is not enough: L1 is still the deadman.  Both together spin.
    assert gamepad_mecanum_twist(_axes(), _buttons(7)) is None

    vx, vy, wz = gamepad_mecanum_twist(_axes(), _buttons(4, 7))
    assert math.isclose(vx, 0.0, abs_tol=1e-9)
    assert math.isclose(vy, 0.0, abs_tol=1e-9)
    assert math.isclose(wz, -0.90, abs_tol=1e-9)   # default = clockwise


def test_turn_around_r2_keeps_fixed_right_direction():
    _, _, right = gamepad_mecanum_twist(_axes(RX=1.0), _buttons(4, 7))
    _, _, left = gamepad_mecanum_twist(_axes(RX=-1.0), _buttons(4, 7))
    # R2 selects clockwise regardless of the right stick; L2 selects CCW.
    assert math.isclose(right, -0.90, abs_tol=1e-9)
    assert math.isclose(left, -0.90, abs_tol=1e-9)


def test_turn_around_ignores_translation_and_scales_with_turbo():
    # Pressing R2 with L1 must not translate even if both sticks are pushed.
    vx, vy, wz = gamepad_mecanum_twist(
        _axes(LY=-1.0, LX=1.0, RX=-1.0), _buttons(4, 7)
    )
    assert math.isclose(vx, 0.0, abs_tol=1e-9)
    assert math.isclose(vy, 0.0, abs_tol=1e-9)
    assert math.isclose(wz, -0.90, abs_tol=1e-9)

    _, _, turbo = gamepad_mecanum_twist(_axes(), _buttons(4, 5, 7))
    assert math.isclose(turbo, -0.90 * 1.6, abs_tol=1e-9)


def test_gamepad_is_disabled_until_manual_mode_in_config():
    # Safety: teleop starts disabled and the dashboard enables it through
    # /robot/gamepad/command only after the operator selects MANUAL
    # (seen in the 2026-11-14 app log: "Gamepad enabled=True" after MANUAL).
    from pathlib import Path

    import yaml

    config = Path(__file__).resolve().parents[1] / "config" / "gamepad.yaml"
    params = yaml.safe_load(config.read_text())["gamepad_driver"]["ros__parameters"]
    assert params["enabled"] is False
    # Deadman (L1) and turbo (R1) buttons stay wired for safety.
    assert params["enable_button"] == 4
    assert params["turbo_button"] == 5


def test_config_matches_new_stick_layout():
    from pathlib import Path

    import yaml

    config = Path(__file__).resolve().parents[1] / "config" / "gamepad.yaml"
    params = yaml.safe_load(config.read_text())["gamepad_driver"]["ros__parameters"]
    # Left stick = 360° mecanum: Y forward (1), X strafe (0).
    assert params["axis_linear_x"] == 1
    assert params["axis_linear_y"] == 0
    # Right stick = rubber-wheel robot: X turn (3), Y forward aux (4).
    assert params["axis_angular_yaw"] == 3
    assert params["axis_linear_x_right"] == 4


def test_r2_trigger_axis_also_triggers_turn_around():
    # The DS4 reports R2 as an analog trigger (axis 5); pulling it past the
    # threshold while L1 is held must turn around, just like the R2 button.
    axes = _axes(RX=1.0)
    axes[R2] = 0.9
    vx, vy, wz = gamepad_mecanum_twist(axes, _buttons(4))
    assert math.isclose(vx, 0.0, abs_tol=1e-9)
    assert math.isclose(vy, 0.0, abs_tol=1e-9)
    assert wz < 0.0

    # Below the threshold nothing changes: the right stick only rotates.
    axes[R2] = 0.1
    vx, vy, wz = gamepad_mecanum_twist(axes, _buttons(4))
    assert math.isclose(vy, 0.0, abs_tol=1e-9)
    assert wz < 0.0


def test_left_stick_keeps_all_eight_directions():
    # The 360 deg mecanum stick is untouched: every diagonal still works and
    # keeps its forward/back component.
    cases = {
        (-1.0, 0.0): (0.22, 0.0),
        (1.0, 0.0): (-0.22, 0.0),
        (0.0, 1.0): (0.0, -0.22),      # stick right -> strafe right
        (0.0, -1.0): (0.0, 0.22),      # stick left  -> strafe left
        (-1.0, 1.0): (DIAG, -DIAG),    # forward-right
        (-1.0, -1.0): (DIAG, DIAG),    # forward-left
        (1.0, 1.0): (-DIAG, -DIAG),    # backward-right
        (1.0, -1.0): (-DIAG, DIAG),    # backward-left
    }
    for (ly, lx), (want_vx, want_vy) in cases.items():
        vx, vy, wz = gamepad_mecanum_twist(_axes(LY=ly, LX=lx), _buttons(4))
        assert math.isclose(vx, want_vx, abs_tol=1e-9)
        assert math.isclose(vy, want_vy, abs_tol=1e-9)
        assert math.isclose(wz, 0.0, abs_tol=1e-9)


def test_diagonal_stops_the_two_idle_wheels_exactly():
    """A 45 deg push on the 360 deg stick must be a TRUE mecanum diagonal.

    The two wheels that are not part of the diagonal have to stop completely
    (0 rpm).  That only happens when the forward and the sideways scale are
    the same, otherwise the idle wheels keep creeping and the diagonal looks
    noisy.
    """
    from mecanum_robot.kinematics import body_to_wheel_rpm

    diag = math.sqrt(0.5)
    for lx, ly, idle in (
        (diag, -diag, (1, 2)),      # forward + right  -> FR, RL idle (log: 60/-2.9/-2.9/60)
        (-diag, -diag, (0, 3)),     # forward + left   -> FL, RR idle
        (diag, diag, (0, 3)),       # backward + right -> FL, RR idle
        (-diag, diag, (1, 2)),      # backward + left  -> FR, RL idle
    ):
        vx, vy, wz = gamepad_mecanum_twist(_axes(LX=lx, LY=ly), _buttons(4))
        assert math.isclose(wz, 0.0, abs_tol=1e-9)
        rpm = body_to_wheel_rpm(vx, vy, wz, 0.237958, 0.209557, 0.040, 60.0)
        for index in idle:
            assert math.isclose(rpm[index], 0.0, abs_tol=1e-9), (lx, ly, rpm)


def test_left_stick_forward_and_strafe_use_the_same_scale():
    """Forward and sideways of the 360 deg stick share one scale."""
    from pathlib import Path

    import yaml

    config = Path(__file__).resolve().parents[1] / "config" / "gamepad.yaml"
    params = yaml.safe_load(config.read_text())["gamepad_driver"]["ros__parameters"]
    assert params["scale_linear_x"] == params["scale_linear_y"]
