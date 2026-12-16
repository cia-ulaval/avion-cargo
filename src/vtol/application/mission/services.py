from collections.abc import Callable
from dataclasses import dataclass
from typing import Protocol

from vtol.application.mission.configuration import MissionConfiguration
from vtol.domain.drone import Drone, DroneStatus
from vtol.domain.payload_peer import PayloadPeer
from vtol.domain.tracking import TargetMeasurement


class PrecisionLanding(Protocol):
    async def start(self) -> None: ...

    async def step(
        self, status: DroneStatus, *, allowed: Callable[[], bool] | None = None
    ) -> TargetMeasurement | None: ...

    async def stop(self) -> None: ...


@dataclass(frozen=True, slots=True)
class MissionServices:
    landing: PrecisionLanding
    drone: Drone
    configuration: MissionConfiguration = MissionConfiguration()
    payload_peer: PayloadPeer | None = None
