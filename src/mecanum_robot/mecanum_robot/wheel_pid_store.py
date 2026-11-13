"""Persistent per-wheel speed-PID calibration.

The STM32 wheel-speed loop needs a per-wheel gain, and the project ships
with the gains at zero, which leaves the chassis without any speed
regulation: the roller coupling of the driven wheels then drags the idle
ones and the inner wheels of a mecanum arc overspeed by roughly 2x.

The gains and the PWM trims measured by
``scripts/calibrate_wheel_pid.py`` are stored here so every controller
start pushes the same calibration to the STM32 instead of relying on a
manual dashboard step that is lost on the next restart.
"""

import json
import os
import tempfile
from pathlib import Path
from typing import Dict, Iterable, List, Optional, Tuple


WHEEL_ORDER: Tuple[str, ...] = ("FL", "FR", "RL", "RR")

#: Gains measured on the robot 2026-11-14 (ADR-015, scripts/pid_sweep_2026-11-14.json):
#: the integral term equalises the four motors, so every wheel tracks 20/35/55 RPM
#: within +/-2 % in both directions with < 4 PWM jitter. ``kp``/``ki`` are in
#: PWM per RPM of speed error (scaled by 255 / max_motor_rpm in the firmware).
DEFAULT_WHEEL_PID: Dict[str, Tuple[float, float, float]] = {
    "FL": (0.5, 2.0, 0.0),
    "FR": (0.5, 2.0, 0.0),
    "RL": (0.5, 2.0, 0.0),
    "RR": (0.5, 2.0, 0.0),
}

#: PWM trim per wheel (FL/FR/RL/RR), the same units as the STM32 ``TRIM``.
#: Zero on purpose: a large static trim pushed low-speed reverse duty below the
#: motor breakaway and made the PID hunt (choppy wheels); Ki does the balancing.
DEFAULT_WHEEL_TRIM: Tuple[int, int, int, int] = (0, 0, 0, 0)


def wheel_pid_path() -> Path:
    config_home = Path(os.environ.get("XDG_CONFIG_HOME", Path.home() / ".config"))
    return config_home / "mecanum_robot" / "wheel_pid.json"


def validate_wheel_pid(values: Dict[str, Iterable[float]]) -> Dict[str, Tuple[float, float, float]]:
    """Validate a per-wheel gain mapping, keeping only the known wheels."""
    if not isinstance(values, dict):
        raise ValueError("PID bánh phải là dict {FL: (kp, ki, kd), ...}")
    result: Dict[str, Tuple[float, float, float]] = {}
    for wheel, gains in values.items():
        name = str(wheel).upper()
        if name not in WHEEL_ORDER:
            continue
        try:
            kp, ki, kd = (float(value) for value in gains)
        except (TypeError, ValueError) as exc:
            raise ValueError(f"PID của bánh {name} phải gồm kp, ki, kd") from exc
        if not all(-1000.0 <= gain <= 1000.0 for gain in (kp, ki, kd)):
            raise ValueError(f"PID của bánh {name} nằm ngoài khoảng cho phép")
        result[name] = (kp, ki, kd)
    missing = [wheel for wheel in WHEEL_ORDER if wheel not in result]
    if missing:
        raise ValueError("Thiếu PID cho bánh: " + ", ".join(missing))
    return result


def validate_wheel_trim(values: Iterable[int]) -> Tuple[int, int, int, int]:
    try:
        result = tuple(int(value) for value in values)
    except (TypeError, ValueError) as exc:
        raise ValueError("Trim phải gồm 4 giá trị nguyên (FL/FR/RL/RR)") from exc
    if len(result) != 4 or any(value < -100 or value > 100 for value in result):
        raise ValueError("Trim phải gồm 4 giá trị nguyên trong khoảng -100..100")
    return result  # type: ignore[return-value]


def load_wheel_pid(path: Optional[Path] = None):
    """Return ``(pid, trim)`` from disk, falling back to the shipped values.

    ``trim`` is ``None`` when no calibrated trim is stored, which tells the
    controller to let its auto-learner refine the wheels instead.
    """
    target = path or wheel_pid_path()
    try:
        data = json.loads(target.read_text(encoding="utf-8"))
        pid = validate_wheel_pid(data["wheel_pid"])
        trim = validate_wheel_trim(data["wheel_trim"])
        return pid, trim
    except (OSError, ValueError, TypeError, KeyError, json.JSONDecodeError):
        return dict(DEFAULT_WHEEL_PID), DEFAULT_WHEEL_TRIM


def save_wheel_pid(pid: Dict[str, Iterable[float]], trim: Iterable[int], path: Optional[Path] = None):
    """Persist the per-wheel PID gains and the PWM trims."""
    validated_pid = validate_wheel_pid(pid)
    validated_trim = validate_wheel_trim(trim)
    target = path or wheel_pid_path()
    target.parent.mkdir(parents=True, exist_ok=True)
    temp_path = None
    try:
        with tempfile.NamedTemporaryFile(
            mode="w", encoding="utf-8", dir=target.parent,
            prefix=f".{target.name}.", suffix=".tmp", delete=False,
        ) as stream:
            temp_path = Path(stream.name)
            json.dump(
                {
                    "wheel_pid": {wheel: list(gains) for wheel, gains in validated_pid.items()},
                    "wheel_trim": list(validated_trim),
                },
                stream,
                indent=2,
            )
            stream.write("\n")
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temp_path, target)
    finally:
        if temp_path is not None and temp_path.exists():
            temp_path.unlink()
    return validated_pid, validated_trim
