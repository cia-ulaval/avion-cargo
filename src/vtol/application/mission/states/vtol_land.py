from vtol.application.mission.context import MissionContext
from vtol.application.mission.decisions import MissionProgress, MissionProgressStatus
from vtol.application.mission.services import MissionServices
from vtol.application.mission.states.base import ExecutableMissionState
from vtol.domain.drone import LandedState
from vtol.domain.mission.flight_section import FlightSection


class VtolLandState(ExecutableMissionState):
    section = FlightSection.VTOL_LAND
    description = "Publishing precision landing targets during the FC's VTOL landing."

    def __init__(self, services: MissionServices):
        super().__init__(services)
        self._entered_at_s: float | None = None
        self._started = False

    @property
    def name(self) -> str:
        return "vtol_land"

    async def start(self, input: MissionContext) -> None:
        await super().start(input)
        self._entered_at_s = input.captured_monotonic_s

    async def exec(self, input: MissionContext) -> MissionProgress:
        from vtol.application.mission.states.failed import MissionFailedState
        from vtol.application.mission.states.idle import IdleState
        from vtol.application.mission.states.payload_transfer import PayloadTransferState

        status = input.drone_status
        config = self.services.configuration
        if input.confirmed_on_ground(config.landed_status_timeout_s, since_s=self._entered_at_s):
            return self.transition(PayloadTransferState(self.services), "Touchdown confirmed by the flight controller.")
        if not input.precision_landing_active(config):
            return self.transition(
                IdleState(self.services), "Precision landing interrupted by flight-controller status."
            )
        if not status.armed or status.landed_state is LandedState.ON_GROUND:
            return MissionProgress(self.section, self.status, "Waiting for a fresh touchdown confirmation.")
        try:
            if not self._started:
                self._started = True
                await self.services.landing.start()
            await self.services.landing.step(status)
        except Exception as error:
            return self.transition(MissionFailedState(str(error)), str(error), MissionProgressStatus.FAILED)
        return await super().exec(input)

    async def stop(self, input: MissionContext) -> None:
        if self._started:
            await self.services.landing.stop()
        await super().stop(input)
