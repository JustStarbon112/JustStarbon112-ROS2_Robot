"""Persistent per-wheel motor direction calibration."""

import json
import os
from pathlib import Path
import tempfile
from typing import Iterable, Optional, Tuple


DEFAULT_MOTOR_POLARITY = (1, 1, 1, 1)


def motor_polarity_path() -> Path:
    config_home = Path(os.environ.get("XDG_CONFIG_HOME", Path.home() / ".config"))
    return config_home / "mecanum_robot" / "motor_polarity.json"


def validate_motor_polarity(values: Iterable[int]) -> Tuple[int, int, int, int]:
    try:
        result = tuple(int(value) for value in values)
    except (TypeError, ValueError) as exc:
        raise ValueError("Cực tính motor phải gồm 4 giá trị +1 hoặc -1 (FL/FR/RL/RR)") from exc
    if len(result) != 4 or any(value not in (-1, 1) for value in result):
        raise ValueError("Cực tính motor chỉ nhận +1 hoặc -1 theo thứ tự FL/FR/RL/RR")
    return result  # type: ignore[return-value]


def load_motor_polarity(path: Optional[Path] = None, fallback=DEFAULT_MOTOR_POLARITY):
    target = path or motor_polarity_path()
    try:
        data = json.loads(target.read_text(encoding="utf-8"))
        return validate_motor_polarity(data["motor_polarity"])
    except (OSError, ValueError, TypeError, KeyError, json.JSONDecodeError):
        return validate_motor_polarity(fallback)


def save_motor_polarity(values: Iterable[int], path: Optional[Path] = None):
    result = validate_motor_polarity(values)
    target = path or motor_polarity_path()
    target.parent.mkdir(parents=True, exist_ok=True)
    temp_path = None
    try:
        with tempfile.NamedTemporaryFile(
            mode="w", encoding="utf-8", dir=target.parent,
            prefix=f".{target.name}.", suffix=".tmp", delete=False,
        ) as stream:
            temp_path = Path(stream.name)
            json.dump({"motor_polarity": result}, stream, indent=2)
            stream.write("\n")
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temp_path, target)
    finally:
        if temp_path is not None and temp_path.exists():
            temp_path.unlink()
    return result
