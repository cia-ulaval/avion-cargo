import time
from dataclasses import dataclass, field

from shared.contracts.messages import PayloadEvent
from vtol.application.mission.configuration import MissionConfiguration
from vtol.domain.drone import DroneMode, DroneStatus, LandedState, VtolState
from vtol.domain.mission.execution_status import MissionExecutionStatus

LANDING_MODES = (DroneMode.QLAND, DroneMode.QLOITER)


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

    @property
    def landing_mode_active(self) -> bool:
        status = self.drone_status
        return status is not None and status.connected and status.mode in LANDING_MODES

    def confirmed_on_ground(self, max_age_s: float, *, since_s: float = 0.0) -> bool:
        return self.fresh_landed_state(max_age_s, since_s=since_s) is LandedState.ON_GROUND

    def fresh_landed_state(self, max_age_s: float, *, since_s: float = 0.0) -> LandedState:
        status = self.drone_status
        if status is None or not status.connected:
            return LandedState.UNKNOWN
        updated = status.landed_state_timestamp_s
        if updated is not None and updated >= since_s and 0 <= self.captured_monotonic_s - updated < max_age_s:
            return status.landed_state
        return LandedState.UNKNOWN

    def precision_landing_active(self, configuration: MissionConfiguration) -> bool:
        status = self.drone_status
        if status is None or not status.connected:
            return False
        if status.mode is DroneMode.QLAND:
            return True
        # AUTO VTOL missions need an explicit landing item; AUTO alone also
        # describes outbound flight, takeoff and return flight.
        current_item = self.current_mission_item
        return (
            status.mode is DroneMode.AUTO
            and current_item is not None
            and current_item == configuration.precision_landing_item_seq
            and status.vtol_state is VtolState.MULTICOPTER
            and self.fresh_landed_state(configuration.landed_status_timeout_s) is not LandedState.UNKNOWN
        )

    @property
    def current_mission_item(self) -> int | None:
        updated = self.mission_execution_status.last_updated_monotonic_s
        status = self.drone_status
        if status is not None and status.connected and updated is not None:
            if 0 <= self.captured_monotonic_s - updated < status.heartbeat_timeout_s:
                return self.mission_execution_status.current_item_seq
        return None
