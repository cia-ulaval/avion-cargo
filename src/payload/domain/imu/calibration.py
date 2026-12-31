from __future__ import annotations

from dataclasses import dataclass
from typing import Literal, Protocol


@dataclass(frozen=True, slots=True)
class ImuCalibrationRequest:
    """A calibration operation explicitly requested by a connected controller."""

    request_id: str
    operator_confirmed_stationary: bool

    def __post_init__(self) -> None:
        if not isinstance(self.request_id, str) or not self.request_id or len(self.request_id) > 96:
            raise ValueError("request_id must be a non-empty string of at most 96 characters")
        if not isinstance(self.operator_confirmed_stationary, bool):
            raise ValueError("operator_confirmed_stationary must be a boolean")


ImuCalibrationState = Literal["accepted", "running", "completed", "failed", "rejected"]


@dataclass(frozen=True, slots=True)
class ImuCalibrationResult:
    """Result reported by the selected IMU provider.

    The upstream Adafruit BNO08x API currently exposes only magnetometer
    accuracy via ``calibration_status``. This result deliberately does not
    claim per-modality accuracy information that the current driver cannot
    provide.
    """

    elapsed_seconds: float
    magnetometer_accuracy: int | None
    calibration_data_saved: bool


class ImuCalibrator(Protocol):
    async def calibrate_and_save(self, duration_seconds: float) -> ImuCalibrationResult: ...
