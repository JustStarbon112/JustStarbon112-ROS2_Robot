from dataclasses import dataclass
from math import pi
from pathlib import Path
from typing import Any, Dict

import yaml


@dataclass
class VehicleConfig:
    mass_kg: float = 4.6
    wheel_diameter_m: float = 0.080
    chassis_length_m: float = 0.360
    chassis_width_m: float = 0.260
    wheelbase_m: float = 0.237958
    track_width_m: float = 0.209557
    encoder_ppr_motor: float = 11.0
    gear_ratio: float = 103.0
    # Measured x1 encoder counts per geared output-wheel revolution, FL/FR/RL/RR.
    # The measured CPR is authoritative for odometry; PPR × ratio is nominal only.
    # Calibrated 2026-10-24 from three 2.00 m straight runs per wheel.
    encoder_counts_per_wheel_rev: tuple = (1048.4, 1076.1, 1096.0, 1048.0)
    # Gearbox output-shaft RPM limit, not the bare DC motor armature speed.
    max_motor_rpm: float = 60.0

    @property
    def wheel_radius_m(self) -> float:
        return self.wheel_diameter_m / 2.0

    @property
    def nominal_counts_per_wheel_rev(self) -> float:
        """Nominal PPR × reduction estimate; do not use in place of measured CPR."""
        return self.encoder_ppr_motor * self.gear_ratio

    @property
    def max_wheel_speed_mps(self) -> float:
        return self.max_motor_rpm * 2.0 * pi * self.wheel_radius_m / 60.0

    def validate(self) -> None:
        positive = {
            "mass_kg": self.mass_kg,
            "wheel_diameter_m": self.wheel_diameter_m,
            "chassis_length_m": self.chassis_length_m,
            "chassis_width_m": self.chassis_width_m,
            "wheelbase_m": self.wheelbase_m,
            "track_width_m": self.track_width_m,
            "encoder_ppr_motor": self.encoder_ppr_motor,
            "gear_ratio": self.gear_ratio,
            "max_motor_rpm": self.max_motor_rpm,
        }
        if len(self.encoder_counts_per_wheel_rev) != 4:
            raise ValueError("Cần đủ 4 giá trị encoder CPR theo thứ tự FL/FR/RL/RR")
        positive["encoder_counts_per_wheel_rev"] = min(self.encoder_counts_per_wheel_rev)
        invalid = [name for name, value in positive.items() if value <= 0.0]
        if invalid:
            raise ValueError("Các thông số phải lớn hơn 0: " + ", ".join(invalid))

    @classmethod
    def from_dict(cls, values: Dict[str, Any]) -> "VehicleConfig":
        known = {name: values[name] for name in cls.__dataclass_fields__ if name in values}
        config = cls(**known)
        config.validate()
        return config


def load_yaml(path: str) -> Dict[str, Any]:
    with Path(path).open("r", encoding="utf-8") as stream:
        return yaml.safe_load(stream) or {}
