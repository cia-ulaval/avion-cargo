import time
from dataclasses import dataclass, field

from shared.contracts.messages import PayloadEvent
from vtol.domain.drone import DroneStatus, LandedState
from vtol.domain.mission.execution_status import MissionExecutionStatus


@dataclass(frozen=True, slots=True)
class PayloadObservation:
    payload_id: str
    event: PayloadEvent
    received_monotonic_s: float


@dataclass(frozen=True, slots=True)
class MissionContext:
    """
    Immutable snapshot of observations available to the VTOL mission logic.
    """

    drone_status: DroneStatus | None = None
    mission_execution_status: MissionExecutionStatus = field(default_factory=MissionExecutionStatus)
    payload_observations: tuple[PayloadObservation, ...] = ()
    captured_monotonic_s: float = field(default_factory=time.monotonic)

    def fresh_landed_state(self, max_age_s: float, *, since_s: float = 0.0) -> LandedState:
        status = self.drone_status
        if status is None or not status.connected:
            return LandedState.UNKNOWN
        updated = status.landed_state_timestamp_s
        if updated is not None and updated >= since_s and 0 <= self.captured_monotonic_s - updated < max_age_s:
            return status.landed_state
        return LandedState.UNKNOWN

    @property
    def current_mission_item(self) -> int | None:
        status = self.drone_status
        if status is not None and status.connected:
            return self.mission_execution_status.current_at(self.captured_monotonic_s, status.heartbeat_timeout_s)
        return None
