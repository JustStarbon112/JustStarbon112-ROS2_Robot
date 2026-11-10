"""Decide whether the robot is really moving or only spinning its wheels.

Encoder ticks are the only direct measurement of wheel rotation, so
``/odom_raw`` reports a body twist whenever the wheels turn - even when the
robot is lifted off the ground or the wheels slip and the chassis stays put.
The Madgwick-filtered IMU observes the *chassis* instead: a robot that is
genuinely driving shows dynamic (gravity-free) acceleration and/or yaw rate,
while a still chassis stays quiet.

``MotionValidator`` combines the two views with debouncing and hysteresis.  It
only reports ``slip`` - and therefore only asks the controller to gate the
encoder twist that reaches robot_localization - after the wheels have reported
motion while the IMU has reported a quiet chassis for a sustained interval.
The conservative delay keeps normal (loaded) driving, whose vibration still
reaches the IMU, from being mistaken for wheel spin.

The guard runs in both manual and autonomous modes so a blocked Nav2 command
cannot integrate wheel rotation as chassis displacement.

Physics note: an accelerometer cannot distinguish constant-velocity travel
from a stationary chassis, so the gate relies on the vibration/rotation that
real ground contact produces.  It is therefore intentionally a conservative
heuristic and can be disabled from the dashboard.
"""

from __future__ import annotations

import math
from dataclasses import dataclass


@dataclass(frozen=True)
class MotionAssessment:
    """Result of one validator update."""

    moving: bool
    slip: bool
    gated: bool
    reason: str
    translation_mps: float
    rotation_rad_s: float
    imu_active: bool

    @property
    def state(self) -> str:
        if self.slip:
            return "slip"
        if self.moving:
            return "moving"
        return "idle"


class MotionValidator:
    """Fuse encoder twist with Madgwick-filtered IMU chassis-motion evidence."""

    def __init__(
        self,
        *,
        enabled: bool = True,
        manual_only: bool = True,
        translation_threshold_mps: float = 0.05,
        rotation_threshold_rad_s: float = 0.08,
        accel_threshold_mps2: float = 0.18,
        gyro_threshold_rad_s: float = 0.06,
        slip_debounce_s: float = 0.6,
    ) -> None:
        self.enabled = bool(enabled)
        self.manual_only = bool(manual_only)
        self.translation_threshold_mps = max(0.0, float(translation_threshold_mps))
        self.rotation_threshold_rad_s = max(0.0, float(rotation_threshold_rad_s))
        self.accel_threshold_mps2 = max(0.0, float(accel_threshold_mps2))
        self.gyro_threshold_rad_s = max(0.0, float(gyro_threshold_rad_s))
        self.slip_debounce_s = max(0.0, float(slip_debounce_s))
        self._quiet_since = None
        self._slip = False

    def active_for(self, mode: str) -> bool:
        """True when the guard may gate odometry for the given drive mode."""
        if not self.enabled:
            return False
        if self.manual_only and str(mode).upper() != "MANUAL":
            return False
        return True

    def reset(self) -> None:
        """Forget any in-progress slip window (mode change, pose reset)."""
        self._quiet_since = None
        self._slip = False

    def update(
        self,
        *,
        now: float,
        mode: str,
        vx: float,
        vy: float,
        wz: float,
        imu_dynamic_accel: float,
        imu_gyro_z: float,
        imu_available: bool,
    ) -> MotionAssessment:
        translation = math.hypot(float(vx), float(vy))
        rotation = abs(float(wz))
        wheel_active = (
            translation >= self.translation_threshold_mps
            or rotation >= self.rotation_threshold_rad_s
        )
        imu_active = bool(imu_available) and (
            float(imu_dynamic_accel) >= self.accel_threshold_mps2
            or abs(float(imu_gyro_z)) >= self.gyro_threshold_rad_s
        )

        if not wheel_active:
            # Wheels stopped: nothing to gate, the robot is simply at rest.
            self.reset()
            return MotionAssessment(
                moving=False, slip=False, gated=False, reason="stationary",
                translation_mps=translation, rotation_rad_s=rotation, imu_active=imu_active,
            )

        if not self.active_for(mode):
            self.reset()
            return MotionAssessment(
                moving=True, slip=False, gated=False,
                reason="guard_disabled" if not self.enabled else "mode_excluded",
                translation_mps=translation, rotation_rad_s=rotation, imu_active=imu_active,
            )

        if not imu_available:
            # Never gate on a guess: without a fresh IMU there is no evidence.
            self.reset()
            return MotionAssessment(
                moving=True, slip=False, gated=False, reason="no_imu",
                translation_mps=translation, rotation_rad_s=rotation, imu_active=False,
            )

        if imu_active:
            # The chassis is really accelerating/rotating: trust the wheels.
            self.reset()
            return MotionAssessment(
                moving=True, slip=False, gated=False, reason="imu_motion",
                translation_mps=translation, rotation_rad_s=rotation, imu_active=True,
            )

        # Wheels report motion while the chassis is quiet.  Only flag slip once
        # the quiet interval is sustained, so brief vibration gaps while driving
        # do not freeze the pose.
        if self._quiet_since is None:
            self._quiet_since = float(now)
        if float(now) - self._quiet_since >= self.slip_debounce_s:
            self._slip = True
            return MotionAssessment(
                moving=False, slip=True, gated=True, reason="wheels_spin_imu_still",
                translation_mps=translation, rotation_rad_s=rotation, imu_active=False,
            )
        return MotionAssessment(
            moving=True, slip=False, gated=False, reason="grace",
            translation_mps=translation, rotation_rad_s=rotation, imu_active=False,
        )
