from vtol.application.mission.context import MissionContext
from vtol.application.mission.decisions import MissionProgress, MissionProgressStatus
from vtol.application.mission.states.base import ExecutableMissionState
from vtol.domain.drone import LandedState
from vtol.domain.mission.flight_section import FlightSection


class PayloadTransferState(ExecutableMissionState):
    section = FlightSection.PAYLOAD_TRANSFER
    status = MissionProgressStatus.WAITING
    description = "Payload drop is not implemented; waiting for the FC to resume the mission."

    @property
    def name(self) -> str:
        return "payload_transfer"

    async def exec(self, input: MissionContext) -> MissionProgress:
        from vtol.application.mission.states.vtol_takeoff import VtolTakeoffState

        status = input.drone_status
        if (
            status is not None
            and status.connected
            and status.armed
            and input.fresh_landed_state(self.services.configuration.landed_status_timeout_s)
            in (LandedState.TAKEOFF, LandedState.IN_AIR)
        ):
            return self.transition(
                VtolTakeoffState(self.services), "FC started the VTOL takeoff after the payload stop."
            )
        return await super().exec(input)
