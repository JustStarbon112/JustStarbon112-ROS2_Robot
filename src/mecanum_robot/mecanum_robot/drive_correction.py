"""Runtime drive corrections: IMU heading hold + encoder-based wheel trim.

Mecanum open-loop direction accuracy is limited by per-wheel speed mismatch
(roller slip, motor spread, battery sag).  Two complementary feedback loops
fix the two dominant error sources:

* ``HeadingHold`` closes the loop on chassis yaw from the Madgwick-filtered
  IMU.  During any pure translation (straight, strafe, diagonal) it converts
  a small heading error into a corrective ``wz`` term - the same strategy
  PX4's MecanumRateControl and every competitive mecanum drivetrain uses.

* ``WheelTrimLearner`` closes a much slower loop on the encoders.  While all
  four wheels are commanded to the same speed *magnitude* (straight, strafe,
  or in-place rotation), any sustained *relative* tracking disagreement
  between the wheels can only come from hardware spread; the learner nudges
  the STM32's per-wheel PWM trim toward agreement.  Trim is a slow, bounded
  feed-forward bias, not a substitute for the fast CCC/PID loop.

Both classes are pure (no ROS imports) so they are unit-testable.
"""

import math
from typing import Iterable, List, Optional, Sequence


def wrap_radians(angle: float) -> float:
    """Wrap an angle into (-pi, pi] so heading errors take the shortest path."""
    return math.atan2(math.sin(angle), math.cos(angle))


class HeadingHold:
    """Yaw-hold PID returning the corrective ``wz`` that keeps a translation straight.

    Positive yaw error (target ahead counter-clockwise of the current yaw)
    yields a positive ``wz`` correction (turn left back toward the target).
    ``update`` is a no-op while disengaged; the owner decides when a command
    is a pure translation and when to release (rotation commanded, stopped,
    IMU stale).
    """

    def __init__(
        self,
        kp: float = 1.2,
        ki: float = 0.15,
        kd: float = 0.05,
        max_correction_rad_s: float = 0.6,
        deadband_rad: float = math.radians(0.8),
        integral_limit: float = 0.35,
    ):
        self.kp = float(kp)
        self.ki = float(ki)
        self.kd = float(kd)
        self.max_correction = abs(float(max_correction_rad_s))
        self.deadband = abs(float(deadband_rad))
        self.integral_limit = abs(float(integral_limit))
        self.target_yaw: Optional[float] = None
        self._integral = 0.0
        self._previous_error: Optional[float] = None

    @property
    def engaged(self) -> bool:
        return self.target_yaw is not None

    def engage(self, yaw: float) -> None:
        """Capture the current yaw as the heading to hold."""
        self.target_yaw = float(yaw)
        self._integral = 0.0
        self._previous_error = None

    def release(self) -> None:
        """Drop the hold (rotation commanded, translation stopped, IMU lost)."""
        self.target_yaw = None
        self._integral = 0.0
        self._previous_error = None

    def update(self, yaw: float, dt: float) -> float:
        """Corrective ``wz`` for one yaw sample; 0.0 while disengaged."""
        if self.target_yaw is None:
            return 0.0
        dt = max(1e-3, float(dt))
        error = wrap_radians(self.target_yaw - float(yaw))
        if abs(error) <= self.deadband:
            # Inside the deadband the wheels are already straight enough;
            # clearing the error also stops IMU noise winding the integral.
            error = 0.0
        self._integral = max(
            -self.integral_limit,
            min(self.integral_limit, self._integral + error * dt),
        )
        derivative = 0.0
        if self._previous_error is not None:
            derivative = (error - self._previous_error) / dt
        self._previous_error = error
        correction = self.kp * error + self.ki * self._integral + self.kd * derivative
        return max(-self.max_correction, min(self.max_correction, correction))


class WheelTrimLearner:
    """Adapt per-wheel PWM trim from sustained encoder disagreement.

    Learning only qualifies on *common-magnitude* commands - straight, strafe
    and in-place rotation all command the same |RPM| on every wheel.  There the
    Mecanum inverse kinematics demands matched wheel speeds, so a persistent
    *relative* tracking gap between wheels is hardware spread, not a
    kinematic requirement.  Commands that intentionally split the wheel
    magnitudes (diagonals, curves) are ignored.

    Adjustment is deliberately slow (one PWM step per ``sample_interval_s``
    per offending wheel, clamped to +/-``max_trim``) so it can never chase
    battery sag or traction spikes; the fast correction stays with the
    STM32's CCC/PID loop.
    """

    def __init__(
        self,
        relative_deadband: float = 0.05,
        max_trim: int = 60,
        step: int = 1,
        sample_interval_s: float = 0.5,
        qualify_time_s: float = 0.75,
        min_command_rpm: float = 25.0,
        max_spread_ratio: float = 0.05,
        firmware_limit: int = 100,
    ):
        self.relative_deadband = float(relative_deadband)
        self.max_trim = int(max_trim)
        # Operator/persisted trims may use the STM32's full +/-100 range;
        # only the *learning* is held to the conservative max_trim above.
        self.firmware_limit = abs(int(firmware_limit))
        self.step = max(1, int(step))
        self.sample_interval_s = float(sample_interval_s)
        self.qualify_time_s = float(qualify_time_s)
        self.min_command_rpm = float(min_command_rpm)
        self.max_spread_ratio = float(max_spread_ratio)
        self.trim: List[int] = [0, 0, 0, 0]
        # Signed relative tracking error of the last evaluated sample
        # (negative = slower than the peer wheels); surfaced for diagnostics.
        self.relative_error: List[float] = [0.0, 0.0, 0.0, 0.0]
        self._disagreement_since: Optional[float] = None
        self._last_adjust = 0.0

    def set_trims(self, values: Iterable[int]) -> List[int]:
        """Load externally supplied trims (dashboard or persisted file)."""
        try:
            trimmed = [int(value) for value in values]
        except (TypeError, ValueError):
            return list(self.trim)
        if len(trimmed) != 4:
            return list(self.trim)
        self.trim = [max(-self.firmware_limit, min(self.firmware_limit, v)) for v in trimmed]
        return list(self.trim)

    def reset(self) -> List[int]:
        """Zero every trim and forget the pending disagreement window."""
        self.trim = [0, 0, 0, 0]
        self.relative_error = [0.0, 0.0, 0.0, 0.0]
        self._disagreement_since = None
        self._last_adjust = 0.0
        return list(self.trim)

    def _common_magnitude_command(self, target: Sequence[float]) -> bool:
        magnitudes = [abs(value) for value in target]
        peak = max(magnitudes)
        if peak < self.min_command_rpm:
            return False
        if min(magnitudes) < self.min_command_rpm:
            return False
        return peak - min(magnitudes) <= self.max_spread_ratio * peak

    def update(
        self, target: Sequence[float], measured: Sequence[float], now: float
    ) -> Optional[List[int]]:
        """Evaluate one encoder sample; return the new trim list when adjusted."""
        try:
            commanded = [float(value) for value in target]
            actual = [float(value) for value in measured]
        except (TypeError, ValueError):
            return None
        if len(commanded) != 4 or len(actual) != 4:
            return None
        if not all(math.isfinite(value) for value in commanded + actual):
            return None
        if not self._common_magnitude_command(commanded):
            self._disagreement_since = None
            return None
        # Normalise each wheel's tracking error by its own command magnitude
        # so the wheel direction (forward/backward) cancels out.
        errors = []
        for commanded_rpm, measured_rpm in zip(commanded, actual):
            direction = 1.0 if commanded_rpm >= 0.0 else -1.0
            errors.append(
                direction * (measured_rpm - commanded_rpm) / max(abs(commanded_rpm), 1.0)
            )
        mean_error = sum(errors) / 4.0
        relative = [error - mean_error for error in errors]
        self.relative_error = [round(value, 4) for value in relative]
        if max(abs(value) for value in relative) <= self.relative_deadband:
            self._disagreement_since = None
            return None
        if self._disagreement_since is None:
            self._disagreement_since = now
            return None
        if now - self._disagreement_since < self.qualify_time_s:
            return None
        if now - self._last_adjust < self.sample_interval_s:
            return None
        changed = False
        for index, value in enumerate(relative):
            if value < -self.relative_deadband:
                # Slower than its peers: bias more PWM into this wheel.
                candidate = min(self.max_trim, self.trim[index] + self.step)
            elif value > self.relative_deadband:
                # Faster than its peers: bias less PWM into this wheel.
                candidate = max(-self.max_trim, self.trim[index] - self.step)
            else:
                continue
            if candidate != self.trim[index]:
                self.trim[index] = candidate
                changed = True
        self._last_adjust = now
        return list(self.trim) if changed else None
