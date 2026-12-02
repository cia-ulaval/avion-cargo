from dataclasses import dataclass
from typing import Protocol

from vtol.application.mission.configuration import MissionConfiguration
from vtol.domain.drone import Drone, DroneStatus


class PrecisionLanding(Protocol):
    async def start(self) -> None: ...

    async def step(self, status: DroneStatus) -> None: ...

    async def stop(self) -> None: ...


@dataclass(frozen=True, slots=True)
class MissionServices:
    landing: PrecisionLanding
    drone: Drone
    configuration: MissionConfiguration = MissionConfiguration()
