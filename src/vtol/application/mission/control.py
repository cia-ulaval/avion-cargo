"""Ports between intervention coordination and a vehicle-specific flight adapter."""

from dataclasses import dataclass
from typing import Protocol

from vtol.application.intervention.assistance import AssistanceObservation
from vtol.application.intervention.contracts import Action, DispatchStatus, Observation
from vtol.application.mission.context import MissionContext
from vtol.domain.mission.intervention import Intervention
from vtol.domain.tracking import TargetMeasurement


class LandingAssistance(Protocol):
    """The assistance profile can observe a sortie and request descent only."""

    def observe(self, snapshot: MissionContext) -> AssistanceObservation: ...

    async def request_landing(self) -> DispatchStatus: ...


@dataclass(frozen=True, slots=True)
class FlightReport:
    observation: Observation
    revision: str | None = None
    new_sortie: bool = False
    assist_only: bool = False
    rejection_s: float | None = None


class FlightObserver(Protocol):
    def can_publish(self, snapshot: MissionContext, record: Intervention | None) -> bool: ...

    def observe(
        self, snapshot: MissionContext, record: Intervention | None, target: TargetMeasurement | None
    ) -> FlightReport: ...


class FlightControl(Protocol):
    async def submit(self, action: Action, snapshot: MissionContext) -> DispatchStatus: ...

    async def supervise(self, snapshot: MissionContext) -> None: ...

    async def release(self) -> None: ...

    async def abort(self, snapshot: MissionContext) -> None: ...
