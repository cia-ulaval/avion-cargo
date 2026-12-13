"""Dispatch one companion request and keep its identity separate from FC observations."""

import asyncio
from dataclasses import replace
from uuid import uuid4

from loguru import logger

from vtol.application.intervention.contracts import Action, DispatchStatus, Feedback, FlightCondition
from vtol.application.intervention.manager import InterventionManager
from vtol.application.mission.context import MissionContext
from vtol.application.mission.control import FlightControl, LandingAssistance
from vtol.application.mission.transfer import TransferService


class LandingRequest:
    """One nonblocking dispatch, tracked until the activation phase ends."""

    def __init__(self, control: LandingAssistance, now_s: float):
        self._pending = Feedback(Action.REQUEST_LANDING, DispatchStatus.PENDING, now_s, FlightCondition.HOVERING)
        self._task = asyncio.create_task(control.request_landing(), name="mission-request-landing")

    def feedback(self) -> Feedback:
        if not self._task.done():
            return self._pending
        try:
            return replace(self._pending, status=self._task.result())
        except Exception as exc:
            return replace(self._pending, status=DispatchStatus.UNKNOWN, error=str(exc) or type(exc).__name__)

    async def close(self) -> None:
        # A transport thread cannot be cancelled. Drain it even after an external mode change.
        await asyncio.shield(asyncio.gather(self._task, return_exceptions=True))


class ActionExecutor:
    def __init__(self, manager: InterventionManager, control: FlightControl, transfer: TransferService):
        self._manager = manager
        self._control = control
        self._transfer = transfer

    async def submit(self, action: Action, snapshot: MissionContext, source: FlightCondition) -> Feedback:
        now = snapshot.captured_monotonic_s
        visit = self._manager.current.intervention_id
        if action is Action.START_TRANSFER:
            # Only the peer protocol carries a durable identifier across restarts.
            action_id = self._manager.reserve_transfer()
            self._transfer.start(self._manager.current, now)
            status = DispatchStatus.SENT
        else:
            action_id = uuid4().hex
            status = await self._control.submit(action, snapshot)
        logger.info("DLZ {} request {} {} {}", visit, action_id, action.name, status.name)
        return Feedback(action, status, now, source, action_id)
