import asyncio
from unittest.mock import AsyncMock, Mock

import pytest

from vtol.application.intervention.assistance import AssistanceObservation
from vtol.application.intervention.contracts import DispatchStatus, FlightCondition
from vtol.application.mission.assistance_cycle import AssistanceCycle
from vtol.application.mission.configuration import MissionConfiguration
from vtol.application.mission.context import MissionContext
from vtol.application.mission.control import LandingAssistance
from vtol.application.mission.decisions import MissionProgressStatus
from vtol.application.mission.orchestrator import MissionOrchestrator
from vtol.application.mission.services import PrecisionLanding
from vtol.application.mission.vision import VisionSession


def assistance():
    flight = Mock(spec=LandingAssistance)
    flight.observe.side_effect = lambda snapshot: AssistanceObservation(
        snapshot.captured_monotonic_s,
        condition=FlightCondition.HOVERING,
        airborne=True,
        can_assist=True,
        continuity_limit_s=3,
    )
    landing = AsyncMock(spec=PrecisionLanding)
    config = MissionConfiguration(landing_mode_hold_s=1)
    cycle = AssistanceCycle(config, flight, VisionSession(landing, None))
    return MissionOrchestrator(MissionContext, cycle), flight, landing


@pytest.mark.asyncio
async def test_shutdown_drains_one_outstanding_request_without_suspending_observation():
    mission, flight, landing = assistance()
    started = asyncio.Event()
    release = asyncio.Event()

    async def dispatch():
        started.set()
        await release.wait()
        return DispatchStatus.SENT

    flight.request_landing.side_effect = dispatch
    for now in (0, 1, 1.1):
        await mission.step(MissionContext(captured_monotonic_s=now))
    await asyncio.wait_for(started.wait(), timeout=1)
    progress = await asyncio.wait_for(mission.step(MissionContext(captured_monotonic_s=2)), timeout=1)
    assert progress.status is MissionProgressStatus.ACTIVE
    assert mission.current_state_name == "landing_activation"
    closing = asyncio.create_task(mission.close())
    await asyncio.sleep(0)
    assert not closing.done()
    release.set()
    await asyncio.wait_for(closing, timeout=1)
    flight.request_landing.assert_awaited_once()
    landing.start.assert_not_awaited()


@pytest.mark.asyncio
@pytest.mark.parametrize("blocked", [True, False])
async def test_guard_veto_returns_to_idle_but_transport_failure_stays_failed(blocked):
    mission, flight, landing = assistance()
    if blocked:
        flight.request_landing.return_value = DispatchStatus.NOT_SENT
    else:
        flight.request_landing.side_effect = RuntimeError("transport lost")
    for now in (0, 1, 1.1):
        await mission.step(MissionContext(captured_monotonic_s=now))
    await asyncio.sleep(0)
    progress = await mission.step(MissionContext(captured_monotonic_s=1.2))
    if blocked:
        assert mission.current_state_name == "idle"
        assert progress.status is MissionProgressStatus.ACTIVE
    else:
        assert mission.current_state_name == "mission_failed"
        assert progress.status is MissionProgressStatus.FAILED
        assert progress.description == "transport lost"
        assert (await mission.step(MissionContext(captured_monotonic_s=4))).status is MissionProgressStatus.FAILED
    await mission.close()
    flight.request_landing.assert_awaited_once()
    landing.start.assert_not_awaited()
