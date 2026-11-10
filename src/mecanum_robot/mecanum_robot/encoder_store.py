"""Persistent per-wheel encoder calibration for the dashboard/controller."""

import json
import math
import os
from pathlib import Path
import tempfile
from typing import Iterable, Optional, Tuple


WHEEL_ORDER = ("FL", "FR", "RL", "RR")
#: Calibrated 2026-10-24 from three 2.00 m straight runs per wheel.
DEFAULT_ENCODER_CPR = (1048.4, 1076.1, 1096.0, 1048.0)


def encoder_calibration_path() -> Path:
    """Return the per-user settings path, honoring the standard XDG location."""
    config_home = Path(os.environ.get("XDG_CONFIG_HOME", Path.home() / ".config"))
    return config_home / "mecanum_robot" / "encoder_calibration.json"


def validate_encoder_cpr(values: Iterable[float]) -> Tuple[float, float, float, float]:
    try:
        result = tuple(float(value) for value in values)
    except (TypeError, ValueError) as exc:
        raise ValueError("CPR phải gồm 4 số hợp lệ theo thứ tự FL/FR/RL/RR") from exc
    if len(result) != 4 or any(not math.isfinite(value) or not 50.0 <= value <= 100000.0 for value in result):
        raise ValueError("Mỗi CPR phải nằm trong khoảng 50–100000 count/vòng")
    return result  # type: ignore[return-value]


def load_encoder_cpr(path: Optional[Path] = None, fallback=DEFAULT_ENCODER_CPR):
    """Load calibration, returning fallback if no valid saved setting exists."""
    target = path or encoder_calibration_path()
    try:
        data = json.loads(target.read_text(encoding="utf-8"))
        return validate_encoder_cpr(data["encoder_counts_per_wheel_rev"])
    except (OSError, ValueError, TypeError, KeyError, json.JSONDecodeError):
        return validate_encoder_cpr(fallback)


def save_encoder_cpr(values: Iterable[float], path: Optional[Path] = None):
    """Atomically save a validated calibration so a partial write cannot corrupt it."""
    result = validate_encoder_cpr(values)
    target = path or encoder_calibration_path()
    target.parent.mkdir(parents=True, exist_ok=True)
    temp_path = None
    try:
        with tempfile.NamedTemporaryFile(
            mode="w", encoding="utf-8", dir=target.parent,
            prefix=f".{target.name}.", suffix=".tmp", delete=False,
        ) as stream:
            temp_path = Path(stream.name)
            json.dump({"encoder_counts_per_wheel_rev": result}, stream, indent=2)
            stream.write("\n")
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temp_path, target)
    finally:
        if temp_path is not None and temp_path.exists():
            temp_path.unlink()
    return result


def delete_encoder_cpr(path: Optional[Path] = None) -> None:
    """Remove the user override; package/launch defaults take effect next time."""
    (path or encoder_calibration_path()).unlink(missing_ok=True)
