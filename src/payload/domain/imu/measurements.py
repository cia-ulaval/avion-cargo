from __future__ import annotations

import math
from dataclasses import dataclass
from typing import TypeAlias


def _validate_vector(values: tuple[float, float, float], name: str) -> None:
    if not isinstance(values, tuple) or len(values) != 3:
        raise ValueError(f"{name} must be a tuple of three values")
    if any(
        isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value)
        for value in values
    ):
        raise ValueError(f"{name} must contain three finite values")


def _validate_common(timestamp_monotonic_ns: int, sequence: int) -> None:
    if (
        isinstance(timestamp_monotonic_ns, bool)
        or not isinstance(timestamp_monotonic_ns, int)
        or timestamp_monotonic_ns < 0
    ):
        raise ValueError("timestamp_monotonic_ns must be a non-negative integer")
    if isinstance(sequence, bool) or not isinstance(sequence, int) or sequence < 0:
        raise ValueError("sequence must be a non-negative integer")


@dataclass(frozen=True, slots=True)
class AccelerometerSample:
    """Calibrated acceleration in the IMU frame, including gravity, in m/s².

    ``timestamp_monotonic_ns`` is the host monotonic time at which this
    application first observed the report. The current Adafruit driver does
    not expose the BNO085's report timestamp; a future driver extension can
    supply source-derived timing without changing the event contract.
    """

    timestamp_monotonic_ns: int
    sequence: int
    acceleration_m_s2: tuple[float, float, float]

    def __post_init__(self) -> None:
        _validate_common(self.timestamp_monotonic_ns, self.sequence)
        _validate_vector(self.acceleration_m_s2, "acceleration_m_s2")


@dataclass(frozen=True, slots=True)
class GyroscopeSample:
    """Calibrated angular velocity in the IMU frame, in rad/s."""

    timestamp_monotonic_ns: int
    sequence: int
    angular_velocity_rad_s: tuple[float, float, float]

    def __post_init__(self) -> None:
        _validate_common(self.timestamp_monotonic_ns, self.sequence)
        _validate_vector(self.angular_velocity_rad_s, "angular_velocity_rad_s")


@dataclass(frozen=True, slots=True)
class MagnetometerSample:
    """Calibrated magnetic field in the IMU frame, in microtesla (µT)."""

    timestamp_monotonic_ns: int
    sequence: int
    magnetic_field_uT: tuple[float, float, float]

    def __post_init__(self) -> None:
        _validate_common(self.timestamp_monotonic_ns, self.sequence)
        _validate_vector(self.magnetic_field_uT, "magnetic_field_uT")


ImuEvent: TypeAlias = AccelerometerSample | GyroscopeSample | MagnetometerSample
