"""Coordinate landing assistance without taking ownership of the FC's sortie."""

from dataclasses import replace

from loguru import logger

from shared.application.state_machine import StateMachine
from vtol.application.intervention.assistance import AssistanceObservation, AssistancePhase
from vtol.application.intervention.contracts import Action, Transition
from vtol.application.intervention.state import AssistanceState
from vtol.application.mission.configuration import MissionConfiguration
from vtol.application.mission.context import MissionContext
from vtol.application.mission.control import LandingAssistance
from vtol.application.mission.decisions import MissionProgress, MissionProgressStatus
from vtol.application.mission.executor import LandingRequest
from vtol.application.mission.vision import VisionSession
from vtol.domain.mission.flight_section import FlightSection

_SECTIONS = {
    AssistancePhase.PLANE_TAKEOFF: FlightSection.PLANE_TAKEOFF,
    AssistancePhase.LANDING_ACTIVATION: FlightSection.VTOL_LAND,
    AssistancePhase.VTOL_LAND: FlightSection.VTOL_LAND,
    AssistancePhase.PAYLOAD_TRANSFER: FlightSection.PAYLOAD_TRANSFER,
    AssistancePhase.VTOL_TAKEOFF: FlightSection.VTOL_TAKEOFF,
    AssistancePhase.RETURN_HOME: FlightSection.RETURN_HOME,
}


class AssistanceCycle:
    def __init__(self, config: MissionConfiguration, flight: LandingAssistance, vision: VisionSession):
        self._flight = flight
        self._vision = vision
        self._machine = StateMachine(AssistanceState(config.landing_mode_hold_s, config.mode_change_timeout_s))
        self._phase = AssistancePhase.IDLE
        self._last = AssistanceObservation(0)
        self._request: LandingRequest | None = None
        self._failure: str | None = None

    @property
    def current_state_name(self) -> str:
        return "mission_failed" if self._failure else self._machine.current_state_name

    async def _finish_request(self) -> None:
        if self._request is not None:
            await self._request.close()
            self._request = None

    async def _step(self, snapshot: MissionContext) -> MissionProgress:
        phase = self._phase
        obs = self._flight.observe(snapshot)
        if self._request is not None:
            obs = replace(obs, feedback=self._request.feedback())
        self._last = obs
        decision = await self._machine.exec(obs)
        if decision.failed:
            self._failure = decision.description
            await self.close()
            return MissionProgress(_SECTIONS.get(phase), MissionProgressStatus.FAILED, self._failure)

        await self._vision.set_required(decision.vision_required)
        if decision.vision_required:
            await self._vision.read(snapshot.drone_status if obs.can_assist else None, obs.now_s)
        if isinstance(decision.effect, Transition):
            await self._finish_request()
            self._phase = decision.effect.target
        elif decision.effect is Action.REQUEST_LANDING:
            self._request = LandingRequest(self._flight, obs.now_s)

        status = MissionProgressStatus.ACTIVE
        if not decision.effect:
            if phase is AssistancePhase.IDLE:
                status = MissionProgressStatus.IDLE
            elif phase is AssistancePhase.PAYLOAD_TRANSFER:
                status = MissionProgressStatus.WAITING
        return MissionProgress(_SECTIONS.get(phase), status, decision.description)

    async def step(self, snapshot: MissionContext) -> MissionProgress:
        if self._failure:
            return MissionProgress(None, MissionProgressStatus.FAILED, self._failure)
        try:
            return await self._step(snapshot)
        except Exception as exc:
            self._failure = str(exc) or type(exc).__name__
            logger.exception("Landing assistance stopped")
            await self.close()
            return MissionProgress(_SECTIONS.get(self._phase), MissionProgressStatus.FAILED, self._failure)

    async def close(self) -> None:
        try:
            await self._machine.close(self._last)
            await self._finish_request()
        finally:
            await self._vision.close()
