from vtol.application.mission.states.base import ExecutableMissionState
from vtol.domain.mission.flight_section import FlightSection


class ReturnHomeState(ExecutableMissionState):
    """Observe the FC's return flight; it owns navigation and mission completion."""

    section = FlightSection.RETURN_HOME
    description = "FC is executing the fixed-wing return home."

    @property
    def name(self) -> str:
        return "return_home"
