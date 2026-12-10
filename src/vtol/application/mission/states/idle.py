from vtol.application.mission.context import MissionContext
from vtol.application.mission.decisions import MissionProgress, MissionProgressStatus
from vtol.application.mission.services import MissionServices
from vtol.application.mission.states.base import ExecutableMissionState
from vtol.domain.drone import DroneMode, LandedState


class IdleState(ExecutableMissionState):
    section = None
    status = MissionProgressStatus.IDLE
    description = "Waiting for the next mission cycle."

    def __init__(self, services: MissionServices, *, observe_takeoff: bool = False):
        super().__init__(services)
        self._qloiter_since_s: float | None = None
        self._last_tick_s: float | None = None
        self._observe_takeoff = observe_takeoff

    @property
    def name(self) -> str:
        return "idle"

    async def exec(self, input: MissionContext) -> MissionProgress:
        from vtol.application.mission.states.landing_activation import LandingActivationState
        from vtol.application.mission.states.plane_takeoff import PlaneTakeoffState
        from vtol.application.mission.states.vtol_land import VtolLandState

        status = input.drone_status
        now = input.captured_monotonic_s
        if status is not None and status.connected and status.armed:
            if self._observe_takeoff and (
                status.mode is DroneMode.TAKEOFF
                or (
                    status.mode is DroneMode.AUTO
                    and input.confirmed_on_ground(self.services.configuration.landed_status_timeout_s)
                )
            ):
                return self.transition(PlaneTakeoffState(self.services), "Observing the FC's fixed-wing takeoff.")
            if (
                input.precision_landing_active(self.services.configuration)
                and status.landed_state is not LandedState.ON_GROUND
            ):
                return self.transition(
                    VtolLandState(self.services), "FC landing phase confirmed; activating precision landing."
                )
        if (
            not input.landing_mode_active
            or not status.armed
            or self.services.configuration.dlz_delivery is not None
            or input.fresh_landed_state(self.services.configuration.landed_status_timeout_s)
            not in (LandedState.IN_AIR, LandedState.LANDING)
        ):
            self._qloiter_since_s = None
        elif status.mode is DroneMode.QLAND:
            self._qloiter_since_s = None
        else:
            # A long gap in observation cannot establish continuous QLOITER.
            if self._last_tick_s is not None and now - self._last_tick_s >= status.heartbeat_timeout_s:
                self._qloiter_since_s = None
            if self._qloiter_since_s is None:
                self._qloiter_since_s = now
            elif status.mode_since_monotonic_s is not None:
                # Preserve intermediate HEARTBEAT mode changes drained in one poll.
                self._qloiter_since_s = max(self._qloiter_since_s, status.mode_since_monotonic_s)
            if now - self._qloiter_since_s >= self.services.configuration.landing_mode_hold_s:
                return self.transition(
                    LandingActivationState(self.services, qualified_at_s=now),
                    "QLOITER dwell complete; requesting QLAND.",
                )
        self._last_tick_s = now
        return await super().exec(input)
