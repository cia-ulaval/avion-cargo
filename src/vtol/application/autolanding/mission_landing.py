from __future__ import annotations

import asyncio
from collections.abc import Callable

from vtol.application.autolanding.drone_autolanding_service import DroneAutolandingService
from vtol.domain.drone import DroneStatus
from vtol.domain.tracking import TargetMeasurement


class MissionPrecisionLanding:
    """Create a fresh vision session per landing; MAVLink belongs to the Pi runtime."""

    def __init__(self, service_factory: Callable[[], DroneAutolandingService]):
        self._factory = service_factory
        self._service: DroneAutolandingService | None = None
        self._startup: asyncio.Task | None = None
        self._publication: asyncio.Task | None = None

    async def start(self) -> None:
        if self._startup is not None:
            raise RuntimeError("Precision landing session is already started")
        self._startup = asyncio.create_task(asyncio.to_thread(self._open), name="landing-vision-startup")

    def _open(self) -> None:
        self._service = self._factory()
        if self._service.owns_drone:
            raise ValueError("Mission landing must share the runtime's MAVLink connection")
        self._service.track_target()
        self._service.stream_video()

    async def step(self, status: DroneStatus, *, allowed: Callable[[], bool] | None = None) -> TargetMeasurement | None:
        if self._startup is None:
            raise RuntimeError("Precision landing session is not started")
        if self._startup.done():
            self._startup.result()
            self._publication = asyncio.create_task(
                asyncio.to_thread(self._service.publish_target_position, status, allowed=allowed)
            )
            return await asyncio.shield(self._publication)
        return None

    async def stop(self) -> None:
        if self._startup is None:
            return
        try:
            # Cancelling to_thread would leave camera startup running after state exit.
            await asyncio.shield(self._startup)
        except Exception:
            pass  # step() reports startup failures; partial resources still need closing.
        finally:
            try:
                if self._publication is not None:
                    try:
                        await asyncio.shield(self._publication)
                    except Exception:
                        pass  # step() reports publication failures.
                if self._service is not None:
                    await asyncio.to_thread(self._service.stop)
            finally:
                self._service = None
                self._startup = None
                self._publication = None
