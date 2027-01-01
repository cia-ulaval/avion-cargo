"""Rigid IMU pose relative to the payload chassis, in SDFormat convention."""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from payload.domain.imu.measurements import _validate_vector


@dataclass(frozen=True, slots=True)
class ImuMount:
    """Sensor origin in chassis axes and sensor-to-chassis roll, pitch, yaw."""

    position_m: tuple[float, float, float] = (0.0, 0.0, 0.0)
    rpy_rad: tuple[float, float, float] = (0.0, 0.0, 0.0)

    def __post_init__(self) -> None:
        _validate_vector(self.position_m, "position_m")
        _validate_vector(self.rpy_rad, "rpy_rad")

    def rotation_to_chassis(self) -> np.ndarray:
        """Rotate sensor column vectors with Rz(yaw) @ Ry(pitch) @ Rx(roll)."""
        roll, pitch, yaw = self.rpy_rad
        cr, cp, cy = math.cos(roll), math.cos(pitch), math.cos(yaw)
        sr, sp, sy = math.sin(roll), math.sin(pitch), math.sin(yaw)
        return np.array(
            [
                [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                [-sp, cp * sr, cp * cr],
            ]
        )
