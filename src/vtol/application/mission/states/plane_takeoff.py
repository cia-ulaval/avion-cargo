from vtol.application.mission.context import MissionContext
from vtol.application.mission.decisions import MissionProgress
from vtol.application.mission.states.base import ExecutableMissionState
from vtol.domain.drone import DroneMode, LandedState, VtolState
from vtol.domain.mission.flight_section import FlightSection


class PlaneTakeoffState(ExecutableMissionState):
    section = FlightSection.PLANE_TAKEOFF
    description = "Observing the plane takeoff phase."

    @property
    def name(self) -> str:
        return "plane_takeoff"

    async def exec(self, input: MissionContext) -> MissionProgress:
        from vtol.application.mission.states.idle import IdleState

        status = input.drone_status
        if status is not None and status.connected:
            if input.landing_mode_active or input.precision_landing_active(self.services.configuration):
                return self.transition(IdleState(self.services), "FC entered the landing approach.")
            if (
                status.mode is not DroneMode.TAKEOFF
                and input.fresh_landed_state(self.services.configuration.landed_status_timeout_s) is LandedState.IN_AIR
                and status.vtol_state in (VtolState.FIXED_WING, VtolState.UNDEFINED)
            ):
                return self.transition(
                    IdleState(self.services), "Fixed-wing takeoff complete; FC is following waypoints."
                )
        return await super().exec(input)
