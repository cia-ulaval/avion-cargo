from __future__ import annotations

from payload.domain.imu.calibration import ImuCalibrationResult, ImuCalibrator


class ImuCalibrationService:
    """Orchestrate an explicitly requested calibration/persistence operation."""

    def __init__(self, calibrator: ImuCalibrator) -> None:
        self._calibrator = calibrator

    async def calibrate_and_save(self, *, duration_seconds: float = 10.0) -> ImuCalibrationResult:
        if duration_seconds <= 0:
            raise ValueError("duration_seconds must be positive")
        return await self._calibrator.calibrate_and_save(duration_seconds)
