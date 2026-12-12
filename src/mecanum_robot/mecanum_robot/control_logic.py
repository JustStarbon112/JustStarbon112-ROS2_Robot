"""Pure control helpers shared by the GUI and autonomous controller."""

import math
import time
from typing import Iterable, List, Optional, Sequence, Set


# How long a link may stay silent before the dashboard calls it OFFLINE.
#
# STM32 telemetry is only 2 Hz (0.5 s/frame) and the WSL<->Pi tunnel rides on
# Wi-Fi, where a single retransmit can delay a frame past one second.  A 1.0 s
# window therefore made the indicator flip OFFLINE/ONLINE on every small
# hiccup even though both boards were streaming normally.  3.0 s tolerates a
# couple of lost frames while still reporting a real disconnect quickly.
LINK_FRESH_TIMEOUT_S = 3.0

# ADR-039: một thang PWM 100–200 cho mọi chế độ (tự do/tay cầm, AI, AUTO, MIT, và thanh Nav2 riêng).
# Động cơ 60 rpm: PWM 100 ≈ 30 rpm, PWM 200 ≈ 60 rpm (firmware STM32 coi 200 là trần dùng được, trên 200 bị kẹp).
PWM_MIN = 100
PWM_MAX = 200
MANUAL_PWM_MIN = PWM_MIN
MANUAL_PWM_MAX = PWM_MAX


def clamp_pwm(pwm) -> int:
    """PWM ra lệnh: 0 = dừng, khác 0 ⇒ kẹp trong [100, 200]."""
    try:
        value = int(round(float(pwm)))
    except (TypeError, ValueError):
        return 0
    return 0 if value <= 0 else max(PWM_MIN, min(PWM_MAX, value))


def pwm_fraction(pwm) -> float:
    """Tỉ lệ tốc độ tối đa của bánh ứng với PWM: 100 ⇒ 0.5 (30 rpm), 200 ⇒ 1.0 (60 rpm), 0 ⇒ 0."""
    return clamp_pwm(pwm) / float(PWM_MAX)


def pwm_to_rpm(pwm, max_rpm: float = 60.0) -> float:
    return float(max_rpm) * pwm_fraction(pwm)


def pwm_speed_mps(pwm, max_wheel_mps: float) -> float:
    return float(max_wheel_mps) * pwm_fraction(pwm)

# Controller modes (ADR-030 adds NL: the local AI assistant drives through
# /cmd_vel_nl with exactly the MANUAL safety envelope — single owner, 0.6 s
# command-loss stop, manual PWM cap, heading hold). STOP stays the default.
CONTROL_MODES = ("AUTO", "MANUAL", "MIT", "NAV", "NL")
# Modes whose wheel commands come from a laptop Twist stream and must stop when
# that stream goes silent for 0.6 s.
TWIST_STREAM_MODES = ("MANUAL", "MIT", "NAV", "NL")
# Operator-style modes that use the manual PWM envelope.
MANUAL_ENVELOPE_MODES = ("MANUAL", "MIT", "NL")


def normalize_control_mode(requested: str) -> str:
    """Unknown or empty mode requests fall back to STOP (never to a moving mode)."""
    mode = str(requested or "").strip().upper()
    return mode if mode in CONTROL_MODES else "STOP"


def mcu_mode_for(mode: str) -> str:
    """Laptop-side owners (NAV, MIT, NL) drive the MCU through its MANUAL wheel protocol."""
    return "MANUAL" if mode in ("NAV", "MIT", "NL") else mode


# Fixed in-place turn rate used by the DS4 trigger combinations and the MIT
# phone's two dedicated rotation buttons. ROS +wz is counter-clockwise.
MANUAL_TURN_WZ_RADPS = 0.90


def in_place_turn_twist(
    direction: str, magnitude_radps: float = MANUAL_TURN_WZ_RADPS
) -> tuple[float, float, float]:
    """Return the shared fixed-rate turn command for left/right controls."""
    value = str(direction).strip().lower()
    if value in ("left", "rotl", "counterclockwise", "counter-clockwise"):
        sign = 1.0
    elif value in ("right", "rotr", "clockwise"):
        sign = -1.0
    else:
        raise ValueError("turn direction must be left/rotl or right/rotr")
    magnitude = abs(float(magnitude_radps))
    return 0.0, 0.0, sign * magnitude


def nav_low_speed_boost_factor(
    peak_wheel_rpm: float,
    min_wheel_rpm: float,
    xy_speed_mps: float,
    wz_radps: float,
    max_xy_speed_mps: float,
    max_rotation_radps: float,
) -> float:
    """Scale factor (>= 1) lifting a small Nav2 command to the wheels' minimum stable speed.

    Below ~15 RPM the geared motors stick-slip even with the integral wheel
    PID (measured 2026-11-14: 5-12 RPM targets reached only 8-85 % with PWM
    jitter 7-50, 16 RPM tracked within 5 % with jitter <= 3, ADR-016).
    A command whose fastest wheel would run between 1 RPM and
    ``min_wheel_rpm`` is scaled up so that wheel reaches ``min_wheel_rpm``;
    the result never exceeds the Nav2 linear/rotation limits.  Returns 1.0
    (no change) when disabled (``min_wheel_rpm <= 0``) or not needed.
    """
    peak = abs(float(peak_wheel_rpm))
    floor = float(min_wheel_rpm)
    if floor <= 0.0 or not 1.0 <= peak < floor:
        return 1.0
    factor = floor / peak
    if xy_speed_mps > 1e-6:
        factor = min(factor, float(max_xy_speed_mps) / float(xy_speed_mps))
    if abs(wz_radps) > 1e-6:
        factor = min(factor, float(max_rotation_radps) / abs(float(wz_radps)))
    return max(1.0, factor)


def nav_command_is_noise(
    xy_speed_mps: float,
    wz_radps: float,
    xy_threshold_mps: float = 0.008,
    wz_threshold_radps: float = 0.03,
) -> bool:
    """True when a Nav2 command is planner/smoother noise and should be zeroed.

    ADR-146: the old fixed 0.02 m/s / 0.12 rad/s deadzone also swallowed MPPI's
    final-approach commands (log: 0.016 m/s, wz -0.043), so the robot froze
    8-16 cm from the goal and the goal never succeeded.  Only commands below
    both (much smaller) thresholds are treated as noise; anything larger goes on
    to ``nav_low_speed_boost_factor``.
    """
    return (
        abs(float(xy_speed_mps)) <= float(xy_threshold_mps)
        and abs(float(wz_radps)) < float(wz_threshold_radps)
    )


def slam_teleop_smooth_factor(
    encoder_age_s: float,
    start_s: float,
    hold_s: float,
) -> float:
    """ADR-084: hệ số giảm dần lệnh tay trước ngưỡng dừng cứng khi encoder trễ.

    ADR-050 bắt buộc dừng lệnh MANUAL khi ESP32 encoder cũ hơn ``hold_s`` để
    không chạy mù làm nhòe map SLAM. Chuyển từ tốc độ thường sang zero ngay lập
    tức tạo cảm giác giật. Khi user bật opt-in, hàm này giảm twist tuyến tính
    từ ``start_s`` tới ``hold_s``; tại/kể từ ``hold_s`` trả về 0 để guard cũ vẫn
    dừng hẳn. Không bao giờ trả về > 1 và không kéo dài vùng chạy mù.
    """
    start = float(start_s)
    hold = float(hold_s)
    if not (0.0 <= start < hold):
        raise ValueError("start_s must be >= 0 and strictly below hold_s")
    age = float(encoder_age_s)
    if age <= start:
        return 1.0
    if age >= hold:
        return 0.0
    return max(0.0, min(1.0, (hold - age) / (hold - start)))


def laser_scan_duration_s(time_increment: float, ray_count: int) -> float:
    """Duration from the first to last ray, as defined by LaserScan metadata."""
    try:
        increment = float(time_increment)
        count = int(ray_count)
    except (TypeError, ValueError, OverflowError):
        return 0.0
    if not math.isfinite(increment) or increment <= 0.0 or count < 2:
        return 0.0
    return increment * (count - 1)


def subtract_duration_from_stamp(
    sec: int, nanosec: int, duration_s: float
) -> tuple[int, int]:
    """Backdate a ROS stamp without changing it for invalid/non-positive input."""
    try:
        duration = float(duration_s)
        stamp_ns = int(sec) * 1_000_000_000 + int(nanosec)
    except (TypeError, ValueError, OverflowError):
        return int(sec), int(nanosec)
    if not math.isfinite(duration) or duration <= 0.0:
        return int(sec), int(nanosec)
    shifted_ns = stamp_ns - int(round(duration * 1_000_000_000))
    if shifted_ns <= 0:
        return int(sec), int(nanosec)
    return divmod(shifted_ns, 1_000_000_000)


class KalmanRangeFilter:
    """Lightweight per-ray Kalman smoothing with edge and stale-data resets.

    A beam index is only a short-lived correspondence: when its range changes
    sharply (for example at an obstacle edge while the robot moves), restart
    that beam from the new measurement instead of averaging the two surfaces.
    Invalid/no-return samples also clear the beam state so old obstacles are
    never carried into later scans.
    """

    def __init__(
        self,
        process_variance: float = 0.02,
        measurement_variance: float = 0.01,
        innovation_gate_m: float = 0.30,
        reset_after_s: float = 0.5,
    ) -> None:
        self.process_variance = max(0.0, float(process_variance))
        self.measurement_variance = max(1e-9, float(measurement_variance))
        self.innovation_gate_m = max(0.0, float(innovation_gate_m))
        self.reset_after_s = max(0.0, float(reset_after_s))
        self._values: List[Optional[float]] = []
        self._variances: List[float] = []
        self._last_time: Optional[float] = None
        self._geometry: Optional[tuple] = None

    def reset(self) -> None:
        self._values.clear()
        self._variances.clear()
        self._last_time = None
        self._geometry = None

    def update(
        self,
        ranges: Sequence[float],
        range_min: float,
        range_max: float,
        *,
        now: Optional[float] = None,
        geometry: Optional[tuple] = None,
    ) -> List[float]:
        """Return a filtered copy, preserving invalid/no-return markers."""
        stamp = time.monotonic() if now is None else float(now)
        dt = 0.0 if self._last_time is None else max(0.0, stamp - self._last_time)
        geometry_changed = self._geometry is not None and geometry != self._geometry
        if self._last_time is None or dt > self.reset_after_s or geometry_changed:
            self._values = [None] * len(ranges)
            self._variances = [0.0] * len(ranges)
            dt = 0.0
        elif len(ranges) != len(self._values):
            self._values = [None] * len(ranges)
            self._variances = [0.0] * len(ranges)
            dt = 0.0
        self._last_time = stamp
        self._geometry = geometry

        result: List[float] = []
        for index, raw in enumerate(ranges):
            try:
                measurement = float(raw)
            except (TypeError, ValueError):
                measurement = float("nan")
            if not math.isfinite(measurement) or not range_min <= measurement <= range_max:
                self._values[index] = None
                self._variances[index] = 0.0
                result.append(measurement)
                continue

            previous = self._values[index]
            if previous is None or abs(measurement - previous) > self.innovation_gate_m:
                estimate = measurement
                variance = self.measurement_variance
            else:
                prior_variance = self._variances[index] + self.process_variance * dt
                gain = prior_variance / (prior_variance + self.measurement_variance)
                estimate = previous + gain * (measurement - previous)
                variance = (1.0 - gain) * prior_variance
            self._values[index] = estimate
            self._variances[index] = variance
            result.append(estimate)
        return result


def serial_link_is_fresh(
    status: dict, device: str, timeout_s: float = LINK_FRESH_TIMEOUT_S
) -> bool:
    """True only when the serial port is open and a recent frame was received."""
    if not bool(status.get(f"{device}_connected")):
        return False
    age = status.get(f"{device}_age_s")
    if age is None:
        return False
    try:
        age = float(age)
    except (TypeError, ValueError):
        return False
    return math.isfinite(age) and 0.0 <= age < timeout_s


def controller_telemetry_is_fresh(
    last_received: float, now: float, fresh_s: float = LINK_FRESH_TIMEOUT_S
) -> bool:
    """True while machine 1's controller is still feeding enriched telemetry.

    The control station (machine 2) can also read the Pi's raw bridge topics
    directly.  That fallback only takes over once the controller stream has
    gone quiet, so the richer firmware+controller view wins whenever it is
    actually available.
    """
    return last_received > 0.0 and 0.0 <= now - last_received < fresh_s


def synthesize_links_from_raw(
    merged: dict,
    raw_times: dict,
    now: float,
    timeout_s: float = LINK_FRESH_TIMEOUT_S,
) -> dict:
    """Derive ``*_connected``/``*_age_s`` from raw bridge frames seen HERE.

    The control station (machine 2) reads ``/robot/bridge/{esp32,stm32}/rx``
    directly.  If ``/robot/hardware/status`` is briefly absent (Pi restarting,
    discovery hiccup) the arrival of raw frames still proves the serial link is
    alive, so the dashboard keeps showing ONLINE instead of flapping to OFFLINE.

    The raw frames win over the merged values: they were measured on this
    machine, at the moment the frame really arrived, so they cannot be stale
    the way a value relayed over a congested tunnel can.
    """
    for device in ("esp32", "stm32"):
        last = raw_times.get(device)
        if not last:
            continue
        try:
            age = float(now) - float(last)
        except (TypeError, ValueError):
            continue
        if math.isfinite(age) and 0.0 <= age < timeout_s:
            merged[f"{device}_connected"] = True
            merged[f"{device}_age_s"] = age
    return merged


def merge_gateway_status(
    pi_hardware: dict,
    pi_time: float,
    controller_status: dict,
    controller_time: float,
    now: float,
    stale_s: float = LINK_FRESH_TIMEOUT_S,
) -> dict:
    """Merge the Pi's raw hardware status with the controller's richer status.

    The controller is applied LAST so it wins for the serial-link fields
    (``*_connected`` / ``*_age_s``).  The controller measures those on the
    laptop itself - it knows when the last raw ESP32/STM32 frame arrived here
    - whereas the Pi's copy only says "is the serial port open", and that
    value travels over the same congested Wi-Fi tunnel as the telemetry, so it
    can be stale by several seconds when the link is busy.  Letting the Pi's
    copy win was what made the dashboard flap between ONLINE and OFFLINE
    while the boards were in fact streaming normally.

    The Pi still wins for the fields only it knows: the raw serial-port
    state (``*_port_open``) and the safety relay.
    """
    merged = {}
    if pi_hardware and 0.0 <= now - pi_time < stale_s:
        merged.update(pi_hardware)
    if controller_status and 0.0 <= now - controller_time < stale_s:
        merged.update(controller_status)
    return merged


def keyboard_motion_angle(pressed: Iterable[str]) -> Optional[float]:
    """Return the mecanum angle for pressed arrow names, or None when cancelled."""
    keys: Set[str] = set(pressed)
    forward = int("up" in keys) - int("down" in keys)
    right = int("right" in keys) - int("left" in keys)
    if forward == 0 and right == 0:
        return None
    return math.degrees(math.atan2(right, forward)) % 360.0


def direction_sensor_indices(angle: float) -> tuple[int, ...]:
    """Sensors that protect a translation angle: front, left, right, rear."""
    value = angle % 360.0
    indices = []
    if value <= 67.5 or value >= 292.5:
        indices.append(0)
    if 22.5 <= value <= 157.5:
        indices.append(2)
    if 112.5 <= value <= 247.5:
        indices.append(3)
    if 202.5 <= value <= 337.5:
        indices.append(1)
    return tuple(indices)


def direction_is_blocked(
    angle: float,
    distances: Sequence[Optional[float]],
    stop_cm: Sequence[float],
) -> bool:
    """Fail safe when a sensor needed by the requested direction is absent/close."""
    for index in direction_sensor_indices(angle):
        if index >= len(distances) or distances[index] is None:
            return True
        if float(distances[index]) <= float(stop_cm[index]):
            return True
    return False


def direction_has_obstacle(
    angle: float,
    distances: Sequence[Optional[float]],
    stop_cm: Sequence[float],
) -> bool:
    """Return true only when a valid reading proves the direction is blocked.

    Missing Wi-Fi data is handled fail-safe by the Pi-local interlock, which
    has direct LiDAR access and can stop STM32 without a network round trip.
    """
    for index in direction_sensor_indices(angle):
        if index < len(distances) and distances[index] is not None:
            if float(distances[index]) <= float(stop_cm[index]):
                return True
    return False


def align_scan_to_robot_frame(angle_min: float) -> float:
    """Rotate a raw C1M1 scan by 180 deg so its angles are robot bearings.

    The C1M1 "dead ahead" axis (driver scan angle 0) points to the robot
    REAR - the same side as the USB cable.  The laser frame follows the robot
    convention instead (X towards the nose/camera, Y to the left, Z up), so
    the scan that is handed to RViz, SLAM and Nav2 has to be rotated by
    180 deg.  Without that rotation the beam is drawn on the opposite side
    of the robot and every obstacle ends up mirrored on the map.
    """
    return float(angle_min) + math.pi


def laser_sector_clearances_cm(
    ranges: Sequence[float],
    angle_min: float,
    angle_increment: float,
    range_min: float,
    range_max: float,
    half_width_deg: float = 30.0,
    min_points: int = 3,
    footprint_offsets_cm: Sequence[float] = (18.0, 13.0, 13.0, 18.0),
    angle_offset_rad: float = 0.0,
) -> tuple[Optional[float], Optional[float], Optional[float], Optional[float]]:
    """Return robust clearances measured from the robot perimeter.

    The ``min_points``-th closest ray is used instead of a single minimum so one
    noisy return cannot stop the robot. Positive scan angles point left, while
    the project's mecanum command angles point clockwise/right.
    """
    centers = (0.0, math.pi / 2.0, -math.pi / 2.0, math.pi)
    buckets = [[] for _ in centers]
    half_width = math.radians(half_width_deg)
    for index, raw_value in enumerate(ranges):
        value = float(raw_value)
        if math.isinf(value) and value > 0:
            value = float(range_max)
        if not math.isfinite(value) or value < range_min or value > range_max:
            continue
        angle = angle_min + index * angle_increment + float(angle_offset_rad)
        for bucket, center in zip(buckets, centers):
            error = abs(math.atan2(math.sin(angle - center), math.cos(angle - center)))
            if error <= half_width:
                bucket.append(value * 100.0)
    result = []
    required = max(1, int(min_points))
    for sector, bucket in enumerate(buckets):
        if len(bucket) < required:
            result.append(None)
        else:
            bucket.sort()
            offset = float(footprint_offsets_cm[sector]) if sector < len(footprint_offsets_cm) else 0.0
            result.append(max(0.0, bucket[required - 1] - offset))
    return tuple(result)


def filter_laser_scan(
    ranges: Sequence[float],
    angle_min: float,
    angle_increment: float,
    range_min: float,
    range_max: float,
    *,
    speckle_distance_m: float = 0.30,
    speckle_window: int = 2,
) -> List[float]:
    """Clean one scan before it is handed to SLAM or Nav2.

    The C1M1 driver already compensates the angle and reports clean
    measurements (measured on the robot: no NaN, and only 0.5 % of the
    samples jumping by more than 0.3 m between two consecutive frames).
    What remains are the artefacts that a mapper turns into a phantom
    obstacle:

    * a single spurious short return in the middle of a wall or in free
      space - it is removed when both neighbours are much further away,
    * a value outside the sensor's usable range, which would otherwise be
      interpreted as a hit at the wrong distance,
    * NaN, which propagates into the occupancy grid.

    Returns a new list; the input is not modified.
    """
    values = list(ranges)
    count = len(values)
    if count == 0:
        return values

    def usable(value) -> bool:
        if not isinstance(value, (int, float)) or isinstance(value, bool):
            return False
        number = float(value)
        if math.isnan(number) or math.isinf(number):
            return False
        return range_min <= number <= range_max

    # 1. Keep the "no return" readings in the form ROS 2 expects.  NaN and
    #    infinity both mean "nothing was measured there"; the costmap and the
    #    SLAM back end understand them, so they are left as they are and only
    #    values that are simply out of range are corrected.
    cleaned: List[float] = []
    for value in values:
        if usable(value):
            cleaned.append(float(value))
        elif isinstance(value, (int, float)) and not isinstance(value, bool):
            number = float(value)
            if math.isnan(number) or math.isinf(number):
                cleaned.append(number)      # keep the ROS "no return" marker
            else:
                cleaned.append(float(range_max))
        else:
            cleaned.append(float("nan"))

    # 2. Remove the isolated spikes: a sample that stands out from both of
    #    its neighbours is a stray return, not a surface.
    if speckle_distance_m > 0.0 and count >= 2 * speckle_window + 1:
        flagged = [False] * count
        for index in range(speckle_window, count - speckle_window):
            centre = cleaned[index]
            if not math.isfinite(centre) or centre >= range_max:
                continue
            neighbours = [
                cleaned[index - offset]
                for offset in range(1, speckle_window + 1)
            ] + [
                cleaned[index + offset]
                for offset in range(1, speckle_window + 1)
            ]
            if not all(math.isfinite(value) for value in neighbours):
                continue
            lower = min(neighbours)
            upper = max(neighbours)
            if centre < lower - speckle_distance_m and centre < upper - speckle_distance_m:
                flagged[index] = True
        for index, drop in enumerate(flagged):
            if drop:
                # Mark it as "no return" the same way the driver marks a
                # missing measurement.
                cleaned[index] = float("nan")

    return cleaned


def predictive_stop_distance_cm(
    configured_stop_cm: float,
    forward_speed_mps: float,
    reaction_time_s: float = 0.12,
    braking_deceleration_mps2: float = 1.0,
    maximum_margin_cm: float = 30.0,
) -> float:
    """Trigger early enough to finish braking at the configured clearance."""
    speed = max(0.0, float(forward_speed_mps))
    deceleration = max(0.1, float(braking_deceleration_mps2))
    margin_m = speed * reaction_time_s + speed * speed / (2.0 * deceleration)
    return float(configured_stop_cm) + min(float(maximum_margin_cm), margin_m * 100.0)


def fuse_clearances_cm(
    ultrasonic: Sequence[Optional[float]],
    lidar: Sequence[Optional[float]],
) -> tuple[Optional[float], ...]:
    """Use the closest valid reading from independent collision sources."""
    result = []
    for first, second in zip(ultrasonic, lidar):
        valid = [float(value) for value in (first, second) if value is not None]
        result.append(min(valid) if valid else None)
    return tuple(result)


def gamepad_deadzone(value: float, deadzone: float) -> float:
    """Rescale a stick axis so output is continuous and zero inside the deadzone."""
    if not math.isfinite(value):
        return 0.0
    deadzone = max(0.0, min(0.95, float(deadzone)))
    magnitude = abs(float(value))
    if magnitude <= deadzone:
        return 0.0
    scaled = (magnitude - deadzone) / (1.0 - deadzone)
    return math.copysign(min(1.0, scaled), value)


def gamepad_stick_deadzone(x: float, y: float, deadzone: float) -> tuple[float, float]:
    """Apply a circular deadzone to a 2D stick without changing its heading.

    Filtering X and Y independently bends shallow/diagonal inputs toward an
    axis.  Preserve the stick vector's direction, remapping only its length.
    """
    try:
        x, y = float(x), float(y)
        deadzone = max(0.0, min(0.95, float(deadzone)))
    except (TypeError, ValueError):
        return 0.0, 0.0
    if not (math.isfinite(x) and math.isfinite(y)):
        return 0.0, 0.0
    magnitude = math.hypot(x, y)
    if magnitude <= deadzone:
        return 0.0, 0.0
    # Joystick gates can report a square-corner magnitude above one.
    magnitude = min(1.0, magnitude)
    output_magnitude = (magnitude - deadzone) / (1.0 - deadzone)
    scale = output_magnitude / math.hypot(x, y)
    return x * scale, y * scale


def gamepad_mecanum_twist(
    axes: Sequence[float],
    buttons: Sequence[int],
    *,
    axis_linear_x: int = 1,
    axis_linear_x_right: int = 4,
    axis_linear_y: int = 0,
    axis_angular_yaw: int = 3,
    scale_linear_x: float = 0.22,
    # Same scale as the forward channel on purpose: a 45 deg push on the 360
    # deg stick must produce a TRUE mecanum diagonal, i.e. the two wheels that
    # are not part of the diagonal have to stop completely.
    scale_linear_y: float = 0.22,
    scale_angular_yaw: float = 0.90,
    deadzone: float = 0.08,
    enable_button: int = 4,
    turbo_button: int = 5,
    turbo_scale: float = 1.6,
    turn_around_enabled: bool = True,
    turn_around_button: int = 7,
    turn_around_axis: int = 5,
    turn_around_threshold: float = 0.4,
    turn_around_yaw: float = 0.90,
    turn_around_default_sign: float = -1.0,
    turn_left_button: int = 6,
    turn_left_axis: int = 2,
    turn_left_threshold: float = 0.4,
) -> Optional[tuple]:
    """Map a Sony DualShock 4 ``sensor_msgs/Joy`` message to a mecanum twist.

    Sony's ``Wireless Controller`` on Linux exposes ``axes``
    ``[LX, LY, L2, RX, RY, R2, DX, DY]`` and ``buttons``
    ``[Cross, Circle, Triangle, Square, L1, R1, L2, R2, Share, Options, L3, R3, PS]``.
    The deadman button (L1) must be held before any motion.

    Stick layout (requested by the operator, 2026-10-24):

      * **Left stick** is the 360° mecanum stick: Y up/down = forward/back
        (``vx``), X left/right = sideways strafe (``vy``).  Combining both
        axes on this single stick drives all eight directions - the four
        cardinal moves plus the four diagonals (push up+right for
        forward-right, pull down+left for backward-left, and so on).
      * **Right stick** is a normal rubber-wheel robot controller, NOT an
        8-way stick: Y up/down = forward/back (a second ``vx`` channel summed
        with the left stick and clamped to one stick), X left/right = rotate
        left/right (``wz``).  It never strafes, so it only has four directions
        and pushing it forward always drives straight ahead.
      * **L1 + R2** spins clockwise (right); **L1 + L2** spins
        counter-clockwise (left). Translation is stopped in either mode.

    The returned tuple is ``(vx, vy, wz)`` in the ROS body frame (+x forward,
    +y left, +wz counter-clockwise). ``None`` means the deadman button is not
    held and the caller should keep the robot stopped.
    """

    def axis(index: int) -> float:
        return float(axes[index]) if 0 <= index < len(axes) else 0.0

    def pressed(index: int) -> bool:
        return 0 <= index < len(buttons) and int(buttons[index]) == 1

    if not pressed(enable_button):
        return None
    turbo = float(turbo_scale) if pressed(turbo_button) else 1.0
    # Both sticks report push-forward as a raw negative Y offset; convert to
    # the ROS convention here.  The two forward channels are summed in stick
    # space and clamped to one full stick so double-driving (both Y axes at
    # once) can never exceed the configured speed ceiling.
    # Treat the left stick as one 360-degree vector.  Per-axis deadzones
    # distort diagonal headings, which can make a diagonal push look like
    # almost pure strafe/forward depending on the stick's travel.
    stick_x, stick_y = gamepad_stick_deadzone(
        axis(axis_linear_y), axis(axis_linear_x), deadzone
    )
    forward = -stick_y
    forward_right = gamepad_deadzone(-axis(axis_linear_x_right), deadzone)
    forward_total = max(-1.0, min(1.0, forward + forward_right))
    strafe_right = -stick_x
    turn_right = gamepad_deadzone(axis(axis_angular_yaw), deadzone)
    vx = forward_total * float(scale_linear_x) * turbo
    # Restore the original 8-way stick orientation. The previous direction
    # correction inverted the mecanum strafe component; undo that inversion
    # so left/right and the corresponding diagonals follow the known-good
    # manual behaviour again.
    vy = strafe_right * float(scale_linear_y) * turbo

    # L1 + either trigger turns in a fixed direction. If both triggers are
    # held, stop rather than choosing an ambiguous direction.
    turn_right_mode = bool(turn_around_enabled) and (
        pressed(turn_around_button)
        or axis(turn_around_axis) >= float(turn_around_threshold)
    )
    turn_left_mode = (
        pressed(turn_left_button)
        or axis(turn_left_axis) >= float(turn_left_threshold)
    )
    if turn_right_mode and turn_left_mode:
        return 0.0, 0.0, 0.0
    if turn_right_mode:
        vx_turn, vy_turn, wz_turn = in_place_turn_twist(
            "right", abs(float(turn_around_yaw))
        )
        # Keep the existing R1 turbo behavior for the gamepad.
        return vx_turn, vy_turn, wz_turn * turbo
    if turn_left_mode:
        vx_turn, vy_turn, wz_turn = in_place_turn_twist(
            "left", abs(float(turn_around_yaw))
        )
        return vx_turn, vy_turn, wz_turn * turbo

    # Right stick X rotates the robot like a normal rubber-wheel robot.
    # DS4 X grows to the RIGHT and ROS +wz is counter-clockwise, so the sign
    # is inverted here.  It works while standing still (rotate in place) and
    # while moving (normal arc), never as a strafe.
    wz = -turn_right * float(scale_angular_yaw) * turbo
    return vx, vy, wz


#: STM32 firmware ``MIN_DRIVE_PWM`` (see ``drivePWM()`` in the gateway
#: sketch): open-loop outputs with ``0 < |PWM| < 100`` are snapped up to
#: +-100.  A live floor probe (``scripts/test_mecanum_8_directions.py
#: --probe-floor``) measured the consequence: commanded 10/15/20 RPM all
#: run at ~43-45 RPM at PWM +-100, and the ~9.5 RPM residual pair of a
#: teleop diagonal corner runs at ~44 RPM instead of idling — that fighting
#: pair is what made diagonals/strafes jerky.
MIN_DRIVE_PWM = 100.0


def apply_open_loop_floor_deadband(
    rpm_values: Iterable[float],
    max_motor_rpm: float,
    min_drive_pwm: float = MIN_DRIVE_PWM,
) -> List[float]:
    """Zero wheel targets the STM32 open-loop floor would snap up to.

    Any commanded wheel speed whose PWM equivalent falls below the firmware
    floor would physically run at floor speed (~23.5 RPM free-run at 60 RPM
    motors), so it is cleaner to command a true zero: the firmware then
    dynamic-brakes that wheel (``brakeIdle``) instead of overspeeding it.
    This turns a mecanum diagonal's residual pair into a real idle pair and
    removes the low-stick plateau that made strafes jump.

    The zeroing is only safe while the four targets are meant to describe
    ONE motion.  During a turn the slow side of the arc legitimately drops
    below the floor, and zeroing it there does not idle that wheel - it
    changes the commanded motion: a car-style steer at full lock asked for
    60/20 RPM became 60/0 RPM, which pivots the robot instead of tracing
    an arc (measured 2x the intended turn radius).  The closed wheel-speed
    loop can hold a slow wheel below the open-loop floor, so the slow
    wheels are only zeroed when the pattern does not ask for a real turn.

    A turn is detected from the wheel pattern itself, using the same
    forward kinematics the controller uses: a car-style steer puts the
    slow pair on ONE SIDE (both right wheels slow when turning right),
    which shows up as a real yaw rate, while a strafe puts the slow pair
    diagonally (FR/RL) and asks for no rotation at all.  The diagonal
    residual therefore keeps being zeroed exactly as before.

    Targets at or above the floor pass through untouched, so full-speed
    driving, the dashboard's PWM slider minimum (PWM 100) and turbo are
    unaffected.  Returns the input values unchanged when the arguments are
    not usable numbers.
    """
    try:
        maximum = float(max_motor_rpm)
        floor_rpm = float(min_drive_pwm) / 255.0 * maximum
    except (TypeError, ValueError):
        return list(rpm_values)
    if not (math.isfinite(floor_rpm) and floor_rpm > 0.0):
        return list(rpm_values)
    values: List[float] = []
    for value in rpm_values:
        try:
            values.append(float(value))
        except (TypeError, ValueError):
            return list(rpm_values)
    if len(values) == 4 and _pattern_asks_for_turn(values, floor_rpm):
        # A real turn: the slow wheels belong to the arc and the closed
        # loop can hold them below the open-loop floor.
        return values
    result: List[float] = []
    for value in values:
        if math.isfinite(value) and 0.0 < abs(value) < floor_rpm:
            result.append(0.0)
        else:
            result.append(value)
    return result


def _pattern_asks_for_turn(rpm_values: Sequence[float], floor_rpm: float) -> bool:
    """True when the wheel pattern describes an arc rather than a strafe.

    The yaw rate implied by the four targets is computed with the mecanum
    forward kinematics.  A car-style steer has the slow pair on one side
    and therefore a clearly non-zero yaw rate; a strafe or a mecanum
    diagonal has the slow pair diagonally and asks for no rotation, so its
    residual pair still has to be zeroed.
    """
    try:
        fl, fr, rl, rr = (float(value) for value in rpm_values)
    except (TypeError, ValueError):
        return False
    # RPM -> m/s on the wheel rim.
    scale = 2.0 * math.pi * 0.04 / 60.0
    fl, fr, rl, rr = fl * scale, fr * scale, rl * scale, rr * scale
    half_span = (0.237958 + 0.209557) / 2.0
    yaw_rate = (-fl + fr - rl + rr) / (4.0 * half_span)
    return abs(yaw_rate) * 60.0 / (2.0 * math.pi) >= floor_rpm * 0.5


# STM32 ``PIDW`` / telemetry wheel order (FL, FR, RL, RR).
WHEEL_ORDER: tuple = ("FL", "FR", "RL", "RR")


def rpm4_command(rpm, polarity) -> Optional[str]:
    """Format the STM32 ``RPM4`` feedback line with per-wheel polarity applied.

    The Pi relays this straight from the ESP32 encoder frame so the STM32's
    50 Hz wheel-speed loop never waits on a Wi-Fi round trip through the
    laptop.  Returns None when the frame is malformed so a broken sample is
    dropped instead of feeding garbage into the PID.
    """
    try:
        values = [float(value) for value in rpm]
        signs = [int(sign) for sign in polarity]
    except (TypeError, ValueError):
        return None
    if len(values) != 4 or len(signs) != 4:
        return None
    if any(sign not in (-1, 1) for sign in signs):
        return None
    if not all(math.isfinite(value) for value in values):
        return None
    return "RPM4," + ",".join(
        f"{value * sign:.2f}" for value, sign in zip(values, signs)
    )


def wheel_pid_command(wheel: str, kp: float, ki: float, kd: float) -> str:
    """Build the STM32 ``PIDW,<wheel>,kp,ki,kd`` per-wheel PID command."""
    return "PIDW,{},{:.5f},{:.5f},{:.5f}".format(
        str(wheel).upper(), float(kp), float(ki), float(kd)
    )


def parse_wheel_pid(data: dict) -> Optional[dict]:
    """Extract per-wheel PID gains from STM32 telemetry.

    Returns ``{"FL": (kp, ki, kd), ...}`` when the frame carries
    ``pid_kp``/``pid_ki``/``pid_kd`` four-element arrays, otherwise ``None`` so
    the dashboard can leave its fields untouched.
    """
    kps = data.get("pid_kp")
    kis = data.get("pid_ki")
    kds = data.get("pid_kd")
    if not all(isinstance(values, list) and len(values) == 4 for values in (kps, kis, kds)):
        return None
    try:
        return {
            wheel: (float(kp), float(ki), float(kd))
            for wheel, kp, ki, kd in zip(WHEEL_ORDER, kps, kis, kds)
        }
    except (TypeError, ValueError):
        return None


# ---------------------------------------------------------------- ADR-041/076: camera/YOLO thấy người ⇒ Nav2 đi chậm
NAV_PERSON_SPEED_PCT = 40.0
# ADR-076: /scene chạy 2 Hz khi AI busy; hold 3.5 s chịu được một khung trễ/bỏ lỡ
# để speed limit không nhảy 40 % ↔ 100 % mỗi ~2 s (log 01:02:49-55).
NAV_PERSON_HOLD_S = 3.5


def nav_speed_percent(base_pct: float, person_age_s: Optional[float], enabled: bool,
                      slow_pct: float = NAV_PERSON_SPEED_PCT, hold_s: float = NAV_PERSON_HOLD_S) -> float:
    """Giới hạn tốc độ Nav2 (%): có người gần trong ``hold_s`` giây ⇒ min(base, slow). CHỈ GIẢM, không bao giờ tăng."""
    base = max(0.0, min(100.0, float(base_pct)))
    if enabled and person_age_s is not None and 0.0 <= person_age_s <= hold_s:
        return min(base, float(slow_pct))
    return base


# ---------------------------------------------------------------- ADR-046: thanh PWM tay = giới hạn TỐC ĐỘ bánh khi có PID
#: Sàn duty khi bánh đang được lái tay có PID (firmware nhận 120–140; đo 2026-11-20 kê bánh: PWM 128 ⇒ 0 rpm, 153 ⇒ 13–16 rpm).
MANUAL_BREAKAWAY_PWM_FLOOR = 140


def manual_speed_capped_twist(vx: float, vy: float, wz: float, slider_pwm: int, wheelbase: float, track: float,
                              wheel_radius: float, max_rpm: float) -> tuple:
    """Co (vx, vy, wz) cho bánh nhanh nhất ≤ pwm_to_rpm(slider) (100 ≈ 30 rpm, 200 ≈ 60 rpm) — giữ nguyên hướng/tỉ lệ 4 bánh."""
    from .kinematics import body_to_wheel_rpm
    cap = pwm_to_rpm(slider_pwm, max_rpm)
    peak = max((abs(v) for v in body_to_wheel_rpm(vx, vy, wz, wheelbase, track, wheel_radius, max_rpm)), default=0.0)
    if cap <= 0.0 or peak <= cap:
        return vx, vy, wz
    s = cap / peak
    return vx * s, vy * s, wz * s



class ScanLatencyGate:
    """ADR-150: reject LaserScans that the tunnel delivered late.

    ``latency = receipt wall time - original Pi stamp`` includes the Pi/laptop
    clock offset, so a sliding-window minimum is used as the baseline and only
    the *excess* latency is judged. A scan that sat in the tunnel for ~1 s would
    otherwise be restamped as fresh and drawn at the robot's current pose,
    creating phantom obstacles in free space.
    """

    def __init__(self, max_extra_latency_s: float = 0.35, window_s: float = 30.0,
                 rebaseline_after_s: float = 3.0) -> None:
        self.max_extra_latency_s = float(max_extra_latency_s)
        self.window_s = max(1.0, float(window_s))
        # A sustained offset (e.g. timesyncd stepping the Pi clock) is not a
        # backlog: after this long of uninterrupted "late" scans, re-baseline.
        self.rebaseline_after_s = max(0.5, float(rebaseline_after_s))
        self._samples = []  # (receipt_time, latency)
        self._late_since: Optional[float] = None
        self.last_extra_s = 0.0
        self.rebaselines = 0

    @property
    def enabled(self) -> bool:
        return self.max_extra_latency_s > 0.0

    def baseline(self) -> Optional[float]:
        return min(lat for _t, lat in self._samples) if self._samples else None

    def is_late(self, receipt_time_s: float, stamp_time_s: float) -> bool:
        """Record one scan; True when it should not reach SLAM/AMCL/Nav2."""
        if not self.enabled or stamp_time_s <= 0.0:
            self.last_extra_s = 0.0
            return False
        latency = float(receipt_time_s) - float(stamp_time_s)
        cutoff = float(receipt_time_s) - self.window_s
        self._samples = [(t, lat) for t, lat in self._samples if t >= cutoff]
        self._samples.append((float(receipt_time_s), latency))
        base = self.baseline()
        self.last_extra_s = max(0.0, latency - base) if base is not None else 0.0
        if self.last_extra_s <= self.max_extra_latency_s:
            self._late_since = None
            return False
        if self._late_since is None:
            self._late_since = float(receipt_time_s)
        elif float(receipt_time_s) - self._late_since >= self.rebaseline_after_s:
            self._samples = [(float(receipt_time_s), latency)]
            self._late_since = None
            self.last_extra_s = 0.0
            self.rebaselines += 1
            return False
        return True


# ADR-153: giảm tốc Nav2 khi tunnel/telemetry xấu — mỗi lần đứng tunnel robot đi mù ít hơn.
LINK_EVENT_WINDOW_S = 10.0


def link_speed_factor(event_times: Sequence[float], now: float,
                      window_s: float = LINK_EVENT_WINDOW_S) -> float:
    """Hệ số tốc độ theo số sự kiện link xấu (scan trễ bị bỏ, encoder stale) trong ``window_s`` gần nhất.

    0–2 sự kiện ⇒ 1.0; 3–7 ⇒ 0.6; ≥8 ⇒ 0.4. Hết sự kiện trong cửa sổ ⇒ tự về 1.0.
    """
    recent = sum(1 for t in event_times if 0.0 <= now - t <= window_s)
    if recent >= 8:
        return 0.4
    if recent >= 3:
        return 0.6
    return 1.0
