from __future__ import annotations

from dataclasses import dataclass
from typing import Protocol


@dataclass(frozen=True, slots=True)
class ImuCalibrationResult:
    """Result reported by the selected IMU provider.

    The Adafruit BNO08x API currently exposes only magnetometer accuracy via
    ``calibration_status``. ``magnetometer_accuracy`` is therefore optional;
    this result deliberately does not claim per-modality accuracy information
    that the current driver cannot provide.
    """

    elapsed_seconds: float
    magnetometer_accuracy: int | None
    calibration_data_saved: bool


class ImuCalibrator(Protocol):
    async def calibrate_and_save(self, duration_seconds: float) -> ImuCalibrationResult: ...
