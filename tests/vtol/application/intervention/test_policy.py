import asyncio
from dataclasses import replace

import pytest

from shared.application.state_machine import StateMachine
from vtol.application.intervention.contracts import (
    Action,
    Departure,
    DispatchStatus,
    Feedback,
    FlightCondition,
    Observation,
    Transition,
)
from vtol.application.intervention.policy import ApproachMemory, payload_transfer, precision_landing, resume, standby
from vtol.application.intervention.state import InterventionState
from vtol.domain.mission.intervention import Phase, TransferStatus


def hover(now):
    return Observation(
        now,
        condition=FlightCondition.HOVERING,
        authorized=True,
        at_hold=True,
        airborne=True,
        feedback=Feedback(Action.REQUEST_PRECISION_HOVER, DispatchStatus.SENT, 1),
        acquisition_s=1,
        measurement_s=now,
        horizontal_error_m=0.2,
        ground_speed_mps=0.1,
        vertical_speed_mps=0.1,
    )


def test_full_visit_requires_physical_confirmation_and_one_request_per_action():
    async def scenario():
        machine = StateMachine(InterventionState(Phase.STANDBY, 5))
        actions = []

        async def step(obs):
            decision = await machine.exec(obs)
            if isinstance(decision.effect, Action):
                actions.append(decision.effect)
            return decision

        arriving = replace(hover(1), condition=FlightCondition.NAVIGATING, feedback=None, in_position=True)
        await step(arriving)
        await step(arriving)
        await step(replace(arriving, feedback=hover(1).feedback))
        for tick in range(11, 33):
            await step(hover(tick / 10))
            if actions[-1] is Action.REQUEST_LANDING:
                break
        assert actions == [Action.REQUEST_PRECISION_HOVER, Action.REQUEST_LANDING]
        pending = replace(hover(3.3), feedback=Feedback(Action.REQUEST_LANDING, DispatchStatus.SENT, 3.2))
        assert (await step(pending)).vision_required
        descent = replace(pending, condition=FlightCondition.DESCENDING)
        assert (await step(descent)).vision_required
        ground = replace(descent, touchdown=True, airborne=False)
        assert not (await step(ground)).vision_required
        await step(replace(ground, transfer_ready=True))
        await step(replace(ground, transfer=TransferStatus.REQUESTED, transfer_ready=True))
        await step(replace(ground, transfer=TransferStatus.CONFIRMED))
        await step(replace(ground, departure_ready=True))
        await step(replace(ground, departure=Departure.RUNNING))
        assert machine.current_state_name == "mission_resumption"
        await step(replace(ground, departure=Departure.CONFIRMED))
        assert machine.current_state_name == "standby"
        assert actions == list(Action)

    asyncio.run(scenario())


@pytest.mark.parametrize(
    "change",
    [
        {"acquisition_s": None},
        {"horizontal_error_m": None},
        {"measurement_s": 1.0},
        {"ground_speed_mps": 1.0},
        {"vertical_speed_mps": -0.9},
        {"acquisition_s": 3.0},
    ],
)
def test_stability_requires_continuous_fresh_evidence(change):
    decision, memory = precision_landing(replace(hover(3.1), **change), ApproachMemory(1, 1, 3), 5)
    assert decision.effect is None
    assert memory.centered_since_s != 1


def test_no_transfer_for_external_landing_or_unauthorized_approach():
    obs = replace(hover(1), feedback=None, condition=FlightCondition.DESCENDING, touchdown=True)
    assert precision_landing(obs, ApproachMemory(0), 5)[0].effect == Transition(Phase.STANDBY)
    assert standby(replace(obs, authorized=False, prepare_vision=True)).effect is None
    assert payload_transfer(replace(obs, authorized=False, transfer_ready=True)).failed
    assert resume(replace(obs, departure=Departure.INTERRUPTED)).failed
