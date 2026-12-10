from vtol.application.mission.context import MissionContext
from vtol.application.mission.decisions import MissionProgress
from vtol.application.mission.states.base import ExecutableMissionState
from vtol.domain.mission.flight_section import FlightSection


class ReturnHomeState(ExecutableMissionState):
    """Observe the FC's return flight; it owns navigation and mission completion."""

    section = FlightSection.RETURN_HOME
    description = "FC is executing the fixed-wing return home."

    @property
    def name(self) -> str:
        return "return_home"

    async def exec(self, input: MissionContext) -> MissionProgress:
        from vtol.application.mission.states.idle import IdleState

        status = input.drone_status
        if (
            status is not None
            and not status.armed
            and input.confirmed_on_ground(self.services.configuration.landed_status_timeout_s)
        ):
            return self.transition(
                IdleState(self.services, observe_takeoff=True), "Return complete. Aircraft landed and disarmed."
            )
        return await super().exec(input)
