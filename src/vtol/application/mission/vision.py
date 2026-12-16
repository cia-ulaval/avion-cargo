"""Supervise a single camera session and decouple publication from mission decisions."""

import asyncio
import time

from vtol.application.mission.services import PrecisionLanding
from vtol.domain.drone import DroneStatus
from vtol.domain.tracking import TargetMeasurement


class VisionSession:
    """Periodic driver on the Pi. A deterministic, externally clocked driver is used in trace tests."""

    def __init__(self, landing: PrecisionLanding, period_s: float | None):
        if period_s is not None and period_s <= 0:
            raise ValueError("Publication interval must be positive")
        self._landing = landing
        self._period = period_s
        self._active = False
        self._worker: asyncio.Task | None = None
        self._status: DroneStatus | None = None
        self._measurement: TargetMeasurement | None = None
        self._last_authorization_s = 0.0

    async def read(self, status: DroneStatus | None, now_s: float) -> TargetMeasurement | None:
        if not self._active:
            return None
        self._status = status
        self._last_authorization_s = now_s
        if self._worker is not None and self._worker.done():
            self._worker.result()
        if status is None:
            self._measurement = None
        elif self._period is None:
            await self._publish(status)
        return self._measurement

    def _allowed(self) -> bool:
        status = self._status
        return bool(
            self._active
            and status
            and status.connected
            and (self._period is None or 0 <= time.monotonic() - self._last_authorization_s < 0.4)
        )

    async def _publish(self, status: DroneStatus):
        measurement = await self._landing.step(status, allowed=self._allowed)
        if measurement is not None and self._allowed():
            self._measurement = measurement

    async def _run(self):
        while self._active:
            status = self._status
            if self._allowed():
                await self._publish(status)
            await asyncio.sleep(self._period)

    async def set_required(self, required: bool):
        if self._active == required:
            return
        if required:
            try:
                await self._landing.start()
            except BaseException:
                # The camera or stream may have started before the failure.
                await self._landing.stop()
                raise
            self._active = True
            if self._period is not None:
                self._worker = asyncio.create_task(self._run(), name="mission-target-publication")
        else:
            await self.close()

    async def close(self):
        if not self._active:
            return
        self._status = self._measurement = None
        self._active = False
        if self._worker:
            self._worker.cancel()
            await asyncio.gather(self._worker, return_exceptions=True)
            self._worker = None
        await self._landing.stop()
