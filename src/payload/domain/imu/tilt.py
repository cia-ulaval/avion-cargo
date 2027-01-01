"""Roll and pitch from chassis-frame gyro and gravity, independent of yaw."""

from __future__ import annotations

import math

import numpy as np

from payload.domain.imu.mount import ImuCompensator


class ChassisTilt:
    """Track the world up direction in chassis coordinates.

    A short quiet window supplies the initial direction. Propagate it with
    gyro measurements and slowly correct drift during subsequent stops.
    This estimate neither starts device calibration nor writes sensor data.
    """

    def __init__(self) -> None:
        self._up: np.ndarray | None = None
        self._gyro_ns: int | None = None
        self._omega = np.zeros(3)
        self._quiet_since_ns: int | None = None
        self._last_gravity_ns: int | None = None
        self._gravity_sum = np.zeros(3)

    def up_at(self, timestamp_ns: int) -> np.ndarray | None:
        if self._gyro_ns is None or not 0 <= timestamp_ns - self._gyro_ns <= ImuCompensator.MAX_GYRO_AGE_NS:
            return None
        return self._up

    def update_gyro(self, timestamp_ns: int, omega: np.ndarray) -> None:
        if self._gyro_ns is not None:
            interval = timestamp_ns - self._gyro_ns
            if interval <= 0:
                return
            if interval > ImuCompensator.MAX_GYRO_AGE_NS:
                self._up = None
                self._quiet_since_ns = None
            elif self._up is not None:
                # Rodrigues rotation by the inverse body increment.
                rotation = -0.5e-9 * interval * (self._omega + omega)
                angle = float(np.linalg.norm(rotation))
                if angle > 0:
                    axis = rotation / angle
                    up = self._up
                    self._up = (
                        math.cos(angle) * up
                        + math.sin(angle) * np.cross(axis, up)
                        + (1 - math.cos(angle)) * (axis @ up) * axis
                    )
                    if self._up[2] < 0.5:  # Outside the planar model, heading can become singular.
                        self._up = None
                        self._quiet_since_ns = None
        self._gyro_ns = timestamp_ns
        self._omega = omega
        if np.linalg.norm(omega) > 0.05:
            self._quiet_since_ns = None

    def observe_gravity(self, timestamp_ns: int, acceleration: np.ndarray, *, stopped: bool) -> None:
        magnitude = float(np.linalg.norm(acceleration))
        if (
            not stopped
            or self._gyro_ns is None
            or not 0 <= timestamp_ns - self._gyro_ns <= ImuCompensator.MAX_GYRO_AGE_NS
            or np.linalg.norm(self._omega) > 0.05
            or abs(magnitude - 9.81) > 0.35
            or acceleration[2] < 0.5 * magnitude
        ):
            self._quiet_since_ns = None
            return
        last = self._last_gravity_ns
        if last is not None and timestamp_ns <= last:
            return
        self._last_gravity_ns = timestamp_ns
        direction = acceleration / magnitude
        if self._quiet_since_ns is None or last is None or timestamp_ns - last > ImuCompensator.MAX_GYRO_AGE_NS:
            self._quiet_since_ns = timestamp_ns
            self._gravity_sum = direction
            return
        self._gravity_sum += direction
        if timestamp_ns - self._quiet_since_ns < 200_000_000:
            return
        if self._up is None:
            self._up = self._gravity_sum / np.linalg.norm(self._gravity_sum)
        else:
            gain = 1.0 - math.exp(-(timestamp_ns - last) * 1e-9 / 0.5)
            blended = self._up + gain * (direction - self._up)
            self._up = blended / np.linalg.norm(blended)

    @staticmethod
    def level(vector: np.ndarray, up: np.ndarray) -> np.ndarray:
        """Keep the projected chassis X axis as the horizontal heading reference."""
        left = np.array([0.0, up[2], -up[1]])
        left /= np.linalg.norm(left)
        forward = np.cross(left, up)
        return np.array([forward @ vector, left @ vector, up @ vector])
