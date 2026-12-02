import asyncio

from vtol.application.mission.context import MissionContext
from vtol.application.mission.decisions import MissionProgress, MissionProgressStatus
from vtol.application.mission.services import MissionServices
from vtol.application.mission.states.base import ExecutableMissionState
from vtol.domain.drone import DroneMode, LandedState
from vtol.domain.mission.flight_section import FlightSection


class LandingActivationState(ExecutableMissionState):
    """Request QLAND once, then let FC telemetry confirm the change."""

    section = FlightSection.VTOL_LAND
    description = "Waiting for the flight controller to confirm QLAND."

    def __init__(self, services: MissionServices, *, qualified_at_s: float):
        super().__init__(services)
        self._request: asyncio.Task[bool] | None = None
        self._requested_at_s: float | None = None
        self._qualified_at_s = qualified_at_s

    @property
    def name(self) -> str:
        return "landing_activation"

    async def exec(self, input: MissionContext) -> MissionProgress:
        from vtol.application.mission.states.failed import MissionFailedState
        from vtol.application.mission.states.idle import IdleState
        from vtol.application.mission.states.vtol_land import VtolLandState

        status = input.drone_status
        if not input.landing_mode_active or not status.armed or status.landed_state is LandedState.ON_GROUND:
            return self.transition(
                IdleState(self.services), "Landing activation interrupted by flight-controller status."
            )
        if status.mode is DroneMode.QLAND:
            return self.transition(VtolLandState(self.services), "QLAND confirmed by the flight controller.")
        if input.fresh_landed_state(self.services.configuration.landed_status_timeout_s) not in (
            LandedState.IN_AIR,
            LandedState.LANDING,
        ):
            return self.transition(IdleState(self.services), "Waiting for a fresh airborne confirmation before QLAND.")
        if status.mode_since_monotonic_s is not None and status.mode_since_monotonic_s > self._qualified_at_s:
            return self.transition(IdleState(self.services), "QLOITER was interrupted after the dwell check.")
        try:
            if self._request is None:
                self._requested_at_s = input.captured_monotonic_s
                self._request = asyncio.create_task(
                    asyncio.to_thread(
                        self.services.drone.request_mode, DroneMode.QLAND, expected_modes=(DroneMode.QLOITER,)
                    ),
                    name="mission-request-qland",
                )
            elif self._request.done() and not self._request.result():
                return self.transition(IdleState(self.services), "FC mode changed before the QLAND request.")
            if input.captured_monotonic_s - self._requested_at_s >= self.services.configuration.mode_change_timeout_s:
                raise TimeoutError("Flight controller did not confirm QLAND within the configured timeout")
        except Exception as error:
            return self.transition(MissionFailedState(str(error)), str(error), MissionProgressStatus.FAILED)
        return await super().exec(input)

    async def stop(self, input: MissionContext) -> None:
        if self._request is not None:
            try:
                # Do not leave a transport operation running after this state exits.
                await asyncio.shield(self._request)
            except Exception:
                pass  # exec() reports request failures.
        await super().stop(input)
