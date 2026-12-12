from math import atan2, cos, pi, sin, sqrt
from typing import Iterable, List, Tuple


WHEEL_NAMES = ("FL", "FR", "RL", "RR")

#: Lateral sign for the current FL/FR/RL/RR mecanum wheel arrangement.
#: ROS body +y is left and -y is right; keep the same convention for gamepad,
#: dashboard, Nav2 and the inverse wheel odometry transform.
LATERAL_SIGN = 1.0

# Rotation-only geometry calibration from three measured 180-degree turns
# (wheel travel magnitudes averaged 0.729933 m; configured half-span was
# 0.2237575 m, whose ideal travel is 0.702955 m).  The ratio compensates the
# small repeatable yaw mismatch while leaving forward and strafe calibration
# untouched.  Apply symmetrically to inverse and forward kinematics.
YAW_KINEMATIC_SCALE = 1.0383785851


def body_to_wheel_mps(
    vx: float, vy: float, wz: float, wheelbase: float, track_width: float
) -> List[float]:
    """ROS body twist to FL, FR, RL, RR tangential wheel velocities.

    ``vy`` is expressed in the real robot frame (``+y`` = left).  The
    ``LATERAL_SIGN`` boundary keeps every caller (teleop, dashboard, Nav2 and
    wheel odometry) on that same measured convention.
    """
    k = (wheelbase + track_width) / 2.0 * YAW_KINEMATIC_SCALE
    lateral = LATERAL_SIGN * vy
    return [
        vx - lateral - k * wz,
        vx + lateral + k * wz,
        vx + lateral - k * wz,
        vx - lateral + k * wz,
    ]


def wheel_mps_to_body(
    wheel_mps: Iterable[float], wheelbase: float, track_width: float
) -> Tuple[float, float, float]:
    """FL, FR, RL, RR wheel velocities to the real-robot ROS body twist."""
    fl, fr, rl, rr = list(wheel_mps)
    k = (wheelbase + track_width) / 2.0 * YAW_KINEMATIC_SCALE
    vx = (fl + fr + rl + rr) / 4.0
    vy = LATERAL_SIGN * (-fl + fr + rl - rr) / 4.0
    wz = (-fl + fr - rl + rr) / (4.0 * k)
    return vx, vy, wz


def rpm_to_mps(rpm: float, wheel_radius: float) -> float:
    return rpm * 2.0 * pi * wheel_radius / 60.0


def mps_to_rpm(speed: float, wheel_radius: float) -> float:
    return speed * 60.0 / (2.0 * pi * wheel_radius)


def encoder_deltas_to_wheel_mps(
    count_deltas: Iterable[int],
    counts_per_wheel_rev: Iterable[float],
    wheel_diameter: float,
    dt: float,
) -> List[float]:
    """Convert per-wheel encoder deltas to linear speeds using each wheel's CPR."""
    deltas, cprs = list(count_deltas), list(counts_per_wheel_rev)
    if len(deltas) != 4 or len(cprs) != 4:
        raise ValueError("Cần đúng 4 delta encoder và 4 CPR theo thứ tự FL/FR/RL/RR")
    if dt <= 0.0 or wheel_diameter <= 0.0 or any(cpr <= 0.0 for cpr in cprs):
        raise ValueError("dt, đường kính bánh và CPR phải lớn hơn 0")
    circumference = pi * wheel_diameter
    return [delta * circumference / cpr / dt for delta, cpr in zip(deltas, cprs)]


def body_to_wheel_rpm(
    vx: float,
    vy: float,
    wz: float,
    wheelbase: float,
    track_width: float,
    wheel_radius: float,
    max_rpm: float,
) -> List[float]:
    """Inverse kinematics with a common scale factor for motor saturation.

    The returned order is FL, FR, RL, RR.  Scaling all wheels by the same
    factor preserves the requested Mecanum motion direction when one wheel
    would otherwise exceed the configured motor speed.
    """
    wheel_mps = body_to_wheel_mps(vx, vy, wz, wheelbase, track_width)
    wheel_rpm = [mps_to_rpm(speed, wheel_radius) for speed in wheel_mps]
    return normalize_wheel_speeds(wheel_rpm, max_rpm)


def mass_limited_twist(
    target_twist: Tuple[float, float, float],
    current_twist: Tuple[float, float, float],
    dt: float,
    mass_kg: float,
    chassis_length: float,
    chassis_width: float,
    wheelbase: float,
    track_width: float,
    wheel_radius: float,
    motor_rated_torque_kgcm: float,
    torque_utilization: float,
    max_rpm: float,
) -> Tuple[float, float, float]:
    """Limit IK command acceleration using a simple rigid-body torque model.

    Motor output torque is derated by ``torque_utilization`` to leave reserve
    for mecanum roller losses, uneven load, and current/voltage variation. A
    rectangular mass distribution estimates yaw inertia. The returned body
    twist is integrated in wheel space so the same limit covers translation,
    strafing, and rotation while respecting the configured wheel RPM ceiling.
    """
    if dt <= 0.0 or min(
        mass_kg, chassis_length, chassis_width, wheelbase, track_width,
        wheel_radius, motor_rated_torque_kgcm, max_rpm,
    ) <= 0.0:
        return target_twist
    utilization = max(0.0, min(1.0, torque_utilization))
    if utilization <= 0.0:
        return current_twist

    current_wheels = body_to_wheel_mps(*current_twist, wheelbase, track_width)
    target_wheels = body_to_wheel_mps(*target_twist, wheelbase, track_width)
    max_wheel_speed = max_rpm * 2.0 * pi * wheel_radius / 60.0
    target_peak = max(abs(speed) for speed in target_wheels)
    if target_peak > max_wheel_speed:
        scale = max_wheel_speed / target_peak
        target_wheels = [speed * scale for speed in target_wheels]

    wheel_accel = [(target - current) / dt for target, current in zip(target_wheels, current_wheels)]
    ax, ay, alpha = wheel_mps_to_body(wheel_accel, wheelbase, track_width)
    inertia_z = mass_kg * (chassis_length**2 + chassis_width**2) / 12.0
    half_span = (wheelbase + track_width) / 2.0 * YAW_KINEMATIC_SCALE
    # Least-squares wheel-force allocation for the four mecanum constraints.
    forces_n = [
        (mass_kg * ax - mass_kg * ay - inertia_z * alpha / half_span) / 4.0,
        (mass_kg * ax + mass_kg * ay + inertia_z * alpha / half_span) / 4.0,
        (mass_kg * ax + mass_kg * ay - inertia_z * alpha / half_span) / 4.0,
        (mass_kg * ax - mass_kg * ay + inertia_z * alpha / half_span) / 4.0,
    ]
    required_torque = max(abs(force) for force in forces_n) * wheel_radius
    available_torque = motor_rated_torque_kgcm * 0.0980665 * utilization
    scale = min(1.0, available_torque / max(required_torque, 1e-9))
    limited_wheels = [
        current + (target - current) * scale
        for current, target in zip(current_wheels, target_wheels)
    ]
    return wheel_mps_to_body(limited_wheels, wheelbase, track_width)


def angle_pwm_to_twist(angle_deg: float, pwm: int, max_speed: float) -> Tuple[float, float]:
    from .control_logic import pwm_fraction
    speed = pwm_fraction(pwm) * max_speed          # ADR-039: 100 ⇒ 50 %, 200 ⇒ 100 % tốc độ bánh tối đa
    angle = angle_deg * pi / 180.0
    # Firmware angle: 0 forward, 90 right. ROS +y points left.
    return speed * cos(angle), -speed * sin(angle)


def twist_to_angle_pwm(vx: float, vy: float, max_speed: float) -> Tuple[float, int]:
    speed = sqrt(vx * vx + vy * vy)
    if speed < 1e-6:
        return 0.0, 0
    angle = (-atan2(vy, vx) * 180.0 / pi) % 360.0
    from .control_logic import PWM_MAX, clamp_pwm
    pwm = clamp_pwm(min(1.0, speed / max(max_speed, 1e-6)) * PWM_MAX)
    return angle, pwm


def normalize_wheel_speeds(values: Iterable[float], limit: float) -> List[float]:
    values = list(values)
    peak = max((abs(value) for value in values), default=0.0)
    if peak <= limit or peak <= 1e-9:
        return values
    scale = limit / peak
    return [value * scale for value in values]
