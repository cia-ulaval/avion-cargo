"""Coordinate decisions, persistence and effects. No MAVLink, SQL or flight modes here."""

import time
from dataclasses import replace

from loguru import logger

from shared.application.state_machine import StateMachine
from vtol.application.intervention.contracts import Action, Decision, DispatchStatus, Feedback, Observation, Transition
from vtol.application.intervention.manager import InterventionManager
from vtol.application.intervention.state import InterventionState
from vtol.application.mission.configuration import MissionConfiguration
from vtol.application.mission.context import MissionContext
from vtol.application.mission.control import FlightControl, FlightObserver, FlightReport
from vtol.application.mission.decisions import MissionProgress, MissionProgressStatus
from vtol.application.mission.executor import ActionExecutor
from vtol.application.mission.transfer import TransferService
from vtol.application.mission.vision import VisionSession
from vtol.domain.mission.flight_section import FlightSection
from vtol.domain.mission.intervention import Operation, Phase, TransferStatus

_SECTIONS = {
    Phase.PRECISION_LANDING: FlightSection.VTOL_LAND,
    Phase.PAYLOAD_TRANSFER: FlightSection.PAYLOAD_TRANSFER,
    Phase.MISSION_RESUMPTION: FlightSection.VTOL_TAKEOFF,
}


class InterventionCycle:
    def __init__(
        self,
        config: MissionConfiguration,
        manager: InterventionManager,
        observer: FlightObserver,
        control: FlightControl,
        transfer: TransferService,
        vision: VisionSession,
    ):
        self._manager = manager
        self._observer = observer
        self._control = control
        self._transfer = transfer
        self._vision = vision
        self._executor = ActionExecutor(manager, control, transfer)
        self._stepping = False
        self._timeout = config.mode_change_timeout_s
        self._ground_timeout = config.dlz_delivery.ground_timeout_s
        self._feedback: Feedback | None = None
        self._last = Observation(time.monotonic())
        self._machine = self._create_machine(Phase.STANDBY)
        self._recovered = not manager.available
        self._failure: str | None = None
        self._closed = False

    def _create_machine(self, phase: Phase) -> StateMachine[Observation, Decision]:
        self._phase = phase
        return StateMachine(InterventionState(phase, self._timeout))

    @property
    def current_state_name(self):
        return self._machine.current_state_name

    async def _restore(self, report: FlightReport) -> bool:
        record = self._manager.current
        if not self._recovered:
            return True
        # Reconcile only with the original plan, never blindly re-arm or replay a transfer.
        if report.revision != record.route_revision or record.payload_id != self._manager.payload_id:
            return False
        if record.phase is Phase.PAYLOAD_TRANSFER and report.observation.touchdown:
            if record.transfer is TransferStatus.REQUESTED:
                self._manager.update(transfer=TransferStatus.UNKNOWN)
            await self._machine.close(self._last)
            self._machine = self._create_machine(Phase.PAYLOAD_TRANSFER)
            self._recovered = False
            return True
        return False

    def _transfer_observation(self, snapshot: MissionContext, obs: Observation) -> Observation:
        now = obs.now_s
        record = self._manager.current
        deadline = self._manager.deadline(now, self._ground_timeout)
        result = self._transfer.observe(record, snapshot, deadline)
        if result is not record.transfer:
            self._manager.update(transfer=result)
        # An unresolved operation must never turn into a departure solely due to a timeout.
        known = record.operation is not Operation.UNKNOWN
        return replace(
            obs,
            transfer=result,
            transfer_ready=obs.transfer_ready and known,
            deadline_elapsed=now >= deadline and known,
        )

    async def _transition(self, previous: Phase, target: Phase, report: FlightReport, snapshot: MissionContext):
        self._phase = target
        self._feedback = None
        if target is Phase.PRECISION_LANDING:
            self._manager.begin(report.revision)
        elif target is Phase.PAYLOAD_TRANSFER:
            self._manager.touchdown(snapshot.captured_monotonic_s, self._ground_timeout)
            await self._control.release()
        elif target is Phase.MISSION_RESUMPTION:
            self._manager.update(phase=Phase.MISSION_RESUMPTION)
            await self._transfer.close()
        elif target is Phase.STANDBY:
            end = Phase.COMPLETED if previous is Phase.MISSION_RESUMPTION else Phase.INTERRUPTED
            self._manager.update(phase=end)
            await self._control.release()
        elif target is Phase.INTERRUPTED:
            self._manager.update(phase=target)
            await self._control.abort(snapshot)
            await self._transfer.close()

    async def _step(self, snapshot: MissionContext) -> MissionProgress:
        record = self._manager.current
        allowed = self._observer.can_publish(snapshot, record)
        target = await self._vision.read(snapshot.drone_status if allowed else None, snapshot.captured_monotonic_s)
        report = self._observer.observe(snapshot, record, target)
        if (
            report.new_sortie
            and (self._recovered or self._phase in (Phase.INTERRUPTED, Phase.STANDBY))
            and not self._manager.available
        ):
            self._manager.new_sortie()
            self._recovered = False
            await self._machine.close(self._last)
            self._machine = self._create_machine(Phase.STANDBY)
            self._feedback = None
        if not await self._restore(report):
            await self._vision.set_required(report.assist_only)
            return MissionProgress(
                None, MissionProgressStatus.WAITING, "Waiting for evidence of a new sortie or transfer result."
            )
        phase = self._phase
        feedback = self._feedback
        if (
            feedback
            and feedback.action is not Action.START_TRANSFER
            and report.rejection_s is not None
            and feedback.requested_at_s <= report.rejection_s <= snapshot.captured_monotonic_s
        ):
            feedback = replace(feedback, status=DispatchStatus.REJECTED)
        obs = replace(report.observation, feedback=feedback)
        if phase is Phase.STANDBY and not self._manager.available:
            obs = replace(obs, authorized=False, prepare_vision=report.assist_only)
        if phase is Phase.PAYLOAD_TRANSFER:
            obs = self._transfer_observation(snapshot, obs)
        self._last = obs
        decision = await self._machine.exec(obs)
        await self._vision.set_required(decision.vision_required or report.assist_only)
        if isinstance(decision.effect, Transition):
            await self._transition(phase, decision.effect.target, report, snapshot)
        elif isinstance(decision.effect, Action):
            feedback = await self._executor.submit(decision.effect, snapshot, obs.condition)
            # A guard vetoed the new request. The previous accepted request still owns the mode.
            if feedback.status is not DispatchStatus.NOT_SENT:
                self._feedback = feedback
        elif not decision.failed and obs.authorized and not obs.interrupted:
            await self._control.supervise(snapshot)

        status = MissionProgressStatus.WAITING
        if decision.failed:
            status = MissionProgressStatus.FAILED
        elif decision.effect or phase is Phase.PRECISION_LANDING:
            status = MissionProgressStatus.ACTIVE
        elif phase is Phase.STANDBY:
            status = MissionProgressStatus.IDLE
        return MissionProgress(_SECTIONS.get(phase), status, decision.description)

    async def step(self, snapshot: MissionContext) -> MissionProgress:
        if self._closed:
            raise RuntimeError("Intervention cycle is closed")
        if self._stepping:
            raise RuntimeError("Intervention step already in progress")
        if not self._failure:
            self._stepping = True
            try:
                return await self._step(snapshot)
            except Exception as exc:
                self._failure = str(exc) or type(exc).__name__
                logger.exception("DLZ intervention stopped")
                try:
                    await self._control.abort(snapshot)
                finally:
                    await self._transfer.close()
                    await self._vision.close()
            finally:
                self._stepping = False
        return MissionProgress(None, MissionProgressStatus.FAILED, self._failure)

    async def close(self):
        if self._closed:
            return
        if self._stepping:
            raise RuntimeError("Cannot close the intervention during a step")
        self._closed = True
        try:
            await self._machine.close(self._last)
            await self._control.release()
        finally:
            await self._transfer.close()
            await self._vision.close()
