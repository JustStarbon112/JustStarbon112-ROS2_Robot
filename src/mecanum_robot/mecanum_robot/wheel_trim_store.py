"""Persistent per-wheel PWM trim calibration learned from encoder feedback."""

import json
import os
from pathlib import Path
import tempfile
from typing import Iterable, Optional, Tuple


DEFAULT_WHEEL_TRIM = (0, 0, 0, 0)
TRIM_LIMIT = 100  # matches the STM32 TRIM command's +/- constrain


def wheel_trim_path() -> Path:
    config_home = Path(os.environ.get("XDG_CONFIG_HOME", Path.home() / ".config"))
    return config_home / "mecanum_robot" / "wheel_trim.json"


def validate_wheel_trim(values: Iterable[int]) -> Tuple[int, int, int, int]:
    try:
        result = tuple(int(value) for value in values)
    except (TypeError, ValueError) as exc:
        raise ValueError("Trim PWM phải gồm 4 số nguyên (FL/FR/RL/RR)") from exc
    if len(result) != 4:
        raise ValueError("Trim PWM phải gồm đúng 4 giá trị theo thứ tự FL/FR/RL/RR")
    return tuple(max(-TRIM_LIMIT, min(TRIM_LIMIT, value)) for value in result)  # type: ignore[return-value]


def load_wheel_trim(path: Optional[Path] = None, fallback=DEFAULT_WHEEL_TRIM):
    target = path or wheel_trim_path()
    try:
        data = json.loads(target.read_text(encoding="utf-8"))
        return validate_wheel_trim(data["wheel_trim"])
    except (OSError, ValueError, TypeError, KeyError, json.JSONDecodeError):
        return validate_wheel_trim(fallback)


def save_wheel_trim(values: Iterable[int], path: Optional[Path] = None):
    result = validate_wheel_trim(values)
    target = path or wheel_trim_path()
    target.parent.mkdir(parents=True, exist_ok=True)
    temp_path = None
    try:
        with tempfile.NamedTemporaryFile(
            mode="w", encoding="utf-8", dir=target.parent,
            prefix=f".{target.name}.", suffix=".tmp", delete=False,
        ) as stream:
            temp_path = Path(stream.name)
            json.dump({"wheel_trim": result}, stream, indent=2)
            stream.write("\n")
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temp_path, target)
    finally:
        if temp_path is not None and temp_path.exists():
            temp_path.unlink()
    return result
