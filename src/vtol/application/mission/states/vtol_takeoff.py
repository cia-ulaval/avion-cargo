from vtol.application.mission.context import MissionContext
from vtol.application.mission.decisions import MissionProgress
from vtol.application.mission.states.base import ExecutableMissionState
from vtol.domain.drone import LandedState, VtolState
from vtol.domain.mission.flight_section import FlightSection


class VtolTakeoffState(ExecutableMissionState):
    section = FlightSection.VTOL_TAKEOFF
    description = "Observing the VTOL takeoff phase."

    @property
    def name(self) -> str:
        return "vtol_takeoff"

    async def exec(self, input: MissionContext) -> MissionProgress:
        from vtol.application.mission.states.return_home import ReturnHomeState

        status = input.drone_status
        if (
            status is not None
            and status.connected
            and status.armed
            and status.vtol_state is VtolState.FIXED_WING
            and input.fresh_landed_state(self.services.configuration.landed_status_timeout_s) is LandedState.IN_AIR
        ):
            return self.transition(ReturnHomeState(self.services), "FC transitioned to fixed-wing return flight.")
        return await super().exec(input)
