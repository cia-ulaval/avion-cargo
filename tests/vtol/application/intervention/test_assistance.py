"""Exercise assistance decisions with no vehicle, plan, camera or wall clock."""

from dataclasses import replace

import pytest

from shared.application.state_machine import StateMachine
from vtol.application.intervention.assistance import AssistanceObservation, AssistancePhase
from vtol.application.intervention.contracts import Action, DispatchStatus, Feedback, FlightCondition, Transition
from vtol.application.intervention.state import AssistanceState


def hover(now_s, feedback=None):
    return AssistanceObservation(
        now_s,
        condition=FlightCondition.HOVERING,
        can_assist=True,
        airborne=True,
        continuity_limit_s=2,
        feedback=feedback,
    )


@pytest.mark.asyncio
async def test_dispatch_never_substitutes_for_descent_confirmation():
    machine = StateMachine(AssistanceState(hold_s=1.5, timeout_s=3))
    for now in (0, 1, 1.49):
        assert (await machine.exec(hover(now))).effect is None
    qualified = await machine.exec(hover(1.5))
    assert qualified.effect == Transition(AssistancePhase.LANDING_ACTIVATION)
    request = await machine.exec(hover(1.6))
    assert request.effect is Action.REQUEST_LANDING
    assert not request.vision_required

    for now, status in ((1.7, DispatchStatus.PENDING), (2, DispatchStatus.SENT)):
        waiting = await machine.exec(hover(now, Feedback(Action.REQUEST_LANDING, status, 1.6)))
        assert waiting.effect is None
        assert not waiting.vision_required

    descending = AssistanceObservation(2.1, condition=FlightCondition.DESCENDING, can_assist=True)
    confirmed = await machine.exec(descending)
    assert confirmed.effect == Transition(AssistancePhase.VTOL_LAND)
    assert not confirmed.vision_required
    assert (await machine.exec(replace(descending, now_s=2.2))).vision_required
    touchdown = await machine.exec(AssistanceObservation(2.3, touchdown_s=2.3))
    assert touchdown.effect == Transition(AssistancePhase.PAYLOAD_TRANSFER)
    assert not touchdown.vision_required


@pytest.mark.asyncio
async def test_unsent_request_requires_another_continuous_hover():
    machine = StateMachine(AssistanceState(hold_s=1, timeout_s=3))
    await machine.exec(hover(0))
    await machine.exec(hover(1))
    assert (await machine.exec(hover(1.1))).effect is Action.REQUEST_LANDING
    blocked = Feedback(Action.REQUEST_LANDING, DispatchStatus.NOT_SENT, 1.1)
    assert (await machine.exec(hover(1.2, blocked))).effect == Transition(AssistancePhase.IDLE)
    assert (await machine.exec(hover(2))).effect is None
    assert (await machine.exec(hover(2.9))).effect is None
    assert (await machine.exec(hover(3))).effect == Transition(AssistancePhase.LANDING_ACTIVATION)


@pytest.mark.asyncio
@pytest.mark.parametrize("status", [DispatchStatus.PENDING, DispatchStatus.SENT])
async def test_confirmation_deadline_runs_from_submission_even_if_transport_is_busy(status):
    machine = StateMachine(AssistanceState(hold_s=1, timeout_s=2))
    await machine.exec(hover(0))
    await machine.exec(hover(1))
    assert (await machine.exec(hover(1.5))).effect is Action.REQUEST_LANDING
    feedback = Feedback(Action.REQUEST_LANDING, status, 1.5)
    assert not (await machine.exec(hover(3.49, feedback))).failed
    failure = await machine.exec(hover(3.5, feedback))
    assert failure.failed
    assert failure.effect is None
    assert not failure.vision_required
