from __future__ import annotations

from collections.abc import AsyncIterator
from typing import Protocol

from payload.domain.imu.measurements import ImuEvent


class ImuSensor(Protocol):
    """Application-facing source of calibrated individual IMU measurements."""

    async def start(self) -> None: ...

    async def stop(self) -> None: ...

    def events(self) -> AsyncIterator[ImuEvent]: ...
