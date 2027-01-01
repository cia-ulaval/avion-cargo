"""Rigid IMU pose relative to the payload chassis, in SDFormat convention."""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from payload.domain.imu.measurements import AccelerometerSample, GyroscopeSample, MagnetometerSample, _validate_vector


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


class ImuCompensator:
    """Re-express calibrated sensor vectors in chassis axes at the chassis origin.

    Reports stay immutable and retain their original frame. All three sensors
    share the same mounting rotation. Only acceleration depends on position.
    """

    # Do not differentiate across a dropout, or amplify sub-millisecond
    # bursts when host delivery time is the only available timestamp.
    MAX_GYRO_AGE_NS = 100_000_000
    MIN_DERIVATIVE_INTERVAL_NS = 500_000

    def __init__(self, mount: ImuMount) -> None:
        self._rotation = mount.rotation_to_chassis()
        self._arm = np.asarray(mount.position_m, dtype=float)
        self._offset = bool(self._arm.any())
        self.reset()

    def reset(self) -> None:
        self._gyro_ns: int | None = None
        self._omega = np.zeros(3)
        self._alpha = np.zeros(3)

    def update_gyro(self, sample: GyroscopeSample) -> np.ndarray | None:
        """Store body angular velocity and its causal time derivative."""
        now = sample.timestamp_monotonic_ns
        if self._gyro_ns is not None and now <= self._gyro_ns:
            return None
        omega = self._rotation @ sample.angular_velocity_rad_s
        dt_ns = now - self._gyro_ns if self._gyro_ns is not None else 0
        if self.MIN_DERIVATIVE_INTERVAL_NS <= dt_ns <= self.MAX_GYRO_AGE_NS:
            self._alpha = (omega - self._omega) * (1e9 / dt_ns)
        else:
            self._alpha = np.zeros(3)
        self._gyro_ns = now
        self._omega = omega
        return omega.copy()

    def has_fresh_gyro(self, timestamp_ns: int) -> bool:
        return self._gyro_ns is not None and 0 <= timestamp_ns - self._gyro_ns <= self.MAX_GYRO_AGE_NS

    def acceleration_at_origin(self, sample: AccelerometerSample) -> np.ndarray | None:
        """Remove tangential and centripetal acceleration, retaining gravity."""
        acceleration = self._rotation @ sample.acceleration_m_s2
        if not self._offset:
            return acceleration
        if not self.has_fresh_gyro(sample.timestamp_monotonic_ns):
            return None
        return acceleration - np.cross(self._alpha, self._arm) - np.cross(self._omega, np.cross(self._omega, self._arm))

    def yaw_kinematics(self, up: np.ndarray | None) -> tuple[float, float]:
        """Heading rate of projected chassis X, and its derivative."""
        if up is None:
            return float(self._omega[2]), float(self._alpha[2])
        # For ZYX attitude, yaw rate = (q sin(roll) + r cos(roll)) / cos(pitch).
        # Express it in terms of up, which evolves as -omega x up.
        up_dot = -np.cross(self._omega, up)
        denominator = up[1:] @ up[1:]
        rate = (self._omega[1:] @ up[1:]) / denominator
        numerator_dot = self._alpha[1:] @ up[1:] + self._omega[1:] @ up_dot[1:]
        derivative = (numerator_dot - rate * 2 * (up[1:] @ up_dot[1:])) / denominator
        return float(rate), float(derivative)

    def planar_rotation_acceleration(
        self, timestamp_ns: int, offset_xy_m: tuple[float, float], up: np.ndarray | None = None
    ) -> np.ndarray:
        """Acceleration of a planar reference point relative to the origin."""
        if not self.has_fresh_gyro(timestamp_ns):
            return np.zeros(2)
        x, y = offset_xy_m
        rate, derivative = self.yaw_kinematics(up)
        return derivative * np.array([-y, x]) - rate**2 * np.array([x, y])

    def magnetic_field(self, sample: MagnetometerSample) -> np.ndarray:
        return self._rotation @ sample.magnetic_field_uT
