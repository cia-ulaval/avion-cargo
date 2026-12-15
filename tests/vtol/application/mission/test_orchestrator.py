import asyncio
from dataclasses import replace
from unittest.mock import AsyncMock, Mock

import pytest

from vtol.application.mission.configuration import MissionConfiguration
from vtol.application.mission.context import MissionContext
from vtol.application.mission.decisions import MissionProgressStatus
from vtol.application.mission.orchestrator import MissionOrchestrator
from vtol.application.mission.services import MissionServices, PrecisionLanding
from vtol.domain.drone import Drone, DroneMode, LandedState, VtolState
from vtol.domain.mission.execution_status import MissionExecutionStatus


@pytest.fixture
def snapshot(sample_drone_status):
    def capture(
        now,
        mode=DroneMode.AUTO,
        *,
        armed=True,
        connected=True,
        landed=LandedState.IN_AIR,
        vtol=VtolState.FIXED_WING,
        mission_seq=None,
    ):
        now += 100  # Monotonic timestamps are positive, including pre-approach observations.
        status = replace(
            sample_drone_status(),
            mode=mode,
            armed=armed,
            landed_state=landed,
            vtol_state=vtol,
            landed_state_timestamp_s=now,
        )
        if not connected:
            status.last_heartbeat_s = 1
        return MissionContext(
            drone_status=status,
            captured_monotonic_s=now,
            mission_execution_status=MissionExecutionStatus(current_item_seq=mission_seq, last_updated_monotonic_s=now),
        )

    return capture


def build_mission(configuration=None):
    landing = AsyncMock(spec=PrecisionLanding)
    drone = Mock(spec=Drone)
    drone.request_mode.return_value = True
    services = MissionServices(landing, drone, configuration or MissionConfiguration())
    return MissionOrchestrator(MissionContext, services), landing, drone


async def enter_activation(mission, snapshot):
    for now in range(6):
        await mission.step(snapshot(now, DroneMode.QLOITER))
    assert mission.current_state_name == "landing_activation"


async def enter_landing(mission, snapshot):
    await mission.step(snapshot(0, DroneMode.QLAND))
    await mission.step(snapshot(0.1, DroneMode.QLAND))
    assert mission.current_state_name == "vtol_land"


def test_complete_fc_mission_limits_vision_to_landing_and_never_commands_payload_or_takeoff(snapshot):
    async def scenario():
        mission, landing, drone = build_mission()
        await mission.step(snapshot(-2, DroneMode.TAKEOFF, landed=LandedState.ON_GROUND))
        assert mission.current_state_name == "plane_takeoff"
        await mission.step(snapshot(-1))
        assert mission.current_state_name == "idle"
        landing.start.assert_not_awaited()
        await enter_activation(mission, snapshot)
        await mission.step(snapshot(5.1, DroneMode.QLOITER))
        await mission.step(snapshot(5.2, DroneMode.QLAND))
        drone.request_mode.assert_called_once_with(DroneMode.QLAND, expected_modes=(DroneMode.QLOITER,))
        landing.start.assert_not_awaited()
        await mission.step(snapshot(5.3, DroneMode.QLAND))
        landing.start.assert_awaited_once()
        landing.step.assert_awaited_once()
        await mission.step(snapshot(5.4, DroneMode.QLAND, landed=LandedState.ON_GROUND, armed=False))
        assert mission.current_state_name == "payload_transfer"
        landing.stop.assert_awaited_once()
        progress = await mission.step(snapshot(6, landed=LandedState.ON_GROUND))
        assert progress.status is MissionProgressStatus.WAITING
        assert "not implemented" in progress.description
        await mission.step(snapshot(7, vtol=VtolState.MULTICOPTER))
        assert mission.current_state_name == "vtol_takeoff"
        await mission.step(snapshot(8, vtol=VtolState.TRANSITION_TO_FIXED_WING))
        assert mission.current_state_name == "vtol_takeoff"
        await mission.step(snapshot(9))
        assert mission.current_state_name == "return_home"
        await mission.step(snapshot(10))
        await mission.close()
        landing.stop.assert_awaited_once()
        drone.connect.assert_not_called()
        drone.close.assert_not_called()
        assert len(drone.mock_calls) == 1  # Only the guarded QLAND request.

    asyncio.run(scenario())


@pytest.mark.parametrize("interruption", ["auto", "disarmed", "lost", "ground", "missing"])
def test_qloiter_requires_five_continuous_seconds(snapshot, interruption):
    async def scenario():
        mission, landing, drone = build_mission()
        for now in range(5):
            await mission.step(snapshot(now, DroneMode.QLOITER))
        interrupted = {
            "auto": snapshot(4.5),
            "disarmed": snapshot(4.5, DroneMode.QLOITER, armed=False),
            "lost": snapshot(4.5, DroneMode.QLOITER, connected=False),
            "ground": snapshot(4.5, DroneMode.QLOITER, landed=LandedState.ON_GROUND),
            "missing": MissionContext(captured_monotonic_s=4.5),
        }[interruption]
        await mission.step(interrupted)
        for now in (5, 6, 7, 8, 9, 9.99):
            await mission.step(snapshot(now, DroneMode.QLOITER))
            assert mission.current_state_name == "idle"
        await mission.step(snapshot(10, DroneMode.QLOITER))
        assert mission.current_state_name == "landing_activation"
        landing.start.assert_not_awaited()
        drone.request_mode.assert_not_called()
        await mission.close()

    asyncio.run(scenario())


def test_observation_gap_does_not_count_as_continuous_qloiter(snapshot):
    async def scenario():
        mission, _, _ = build_mission()
        await mission.step(snapshot(0, DroneMode.QLOITER))
        await mission.step(snapshot(6, DroneMode.QLOITER))
        assert mission.current_state_name == "idle"
        await mission.close()

    asyncio.run(scenario())


@pytest.mark.parametrize("mode", [DroneMode.AUTO, DroneMode.MANUAL, DroneMode.QLAND])
def test_pending_activation_rechecks_fc_before_sending_any_command(snapshot, mode):
    async def scenario():
        mission, landing, drone = build_mission()
        await enter_activation(mission, snapshot)
        await mission.step(snapshot(5.1, mode))
        drone.request_mode.assert_not_called()
        landing.start.assert_not_awaited()
        assert mission.current_state_name == ("vtol_land" if mode is DroneMode.QLAND else "idle")
        await mission.close()

    asyncio.run(scenario())


@pytest.mark.parametrize("failure", [None, RuntimeError("mode rejected")])
def test_missing_or_failed_qland_confirmation_stops_without_retries(snapshot, failure):
    async def scenario():
        mission, landing, drone = build_mission()
        if failure:
            drone.request_mode.side_effect = failure
        await enter_activation(mission, snapshot)
        await mission.step(snapshot(5.1, DroneMode.QLOITER))
        await mission.step(snapshot(10.2, DroneMode.QLOITER))
        assert mission.current_state_name == "mission_failed"
        assert (await mission.step(snapshot(11, DroneMode.QLOITER))).status is MissionProgressStatus.FAILED
        drone.request_mode.assert_called_once()
        landing.start.assert_not_awaited()
        await mission.close()

    asyncio.run(scenario())


@pytest.mark.parametrize(
    "mode,connected", [(DroneMode.MANUAL, True), (DroneMode.QLOITER, True), (DroneMode.QLAND, False)]
)
def test_landing_interruption_stops_vision_before_returning_to_idle(snapshot, mode, connected):
    async def scenario():
        mission, landing, _ = build_mission()
        await enter_landing(mission, snapshot)
        await mission.step(snapshot(0.2, mode, connected=connected))
        assert mission.current_state_name == "idle"
        landing.step.assert_awaited_once()
        landing.stop.assert_awaited_once()
        await mission.close()
        landing.stop.assert_awaited_once()

    asyncio.run(scenario())


def test_pending_landing_does_not_open_camera_if_fc_has_changed_mode(snapshot):
    async def scenario():
        mission, landing, _ = build_mission()
        await mission.step(snapshot(0, DroneMode.QLAND))
        await mission.step(snapshot(0.1, DroneMode.MANUAL))
        landing.start.assert_not_awaited()
        await mission.close()

    asyncio.run(scenario())


def test_touchdown_needs_fresh_message_and_handles_disarm_arriving_first(snapshot):
    async def scenario():
        mission, landing, _ = build_mission()
        await enter_landing(mission, snapshot)
        stale = snapshot(3, DroneMode.QLAND, landed=LandedState.ON_GROUND, armed=False)
        stale.drone_status.landed_state_timestamp_s = 0.05
        await mission.step(stale)
        assert mission.current_state_name == "vtol_land"
        landing.step.assert_awaited_once()
        await mission.step(snapshot(3.1, DroneMode.QLAND, landed=LandedState.ON_GROUND, armed=False))
        assert mission.current_state_name == "payload_transfer"
        landing.stop.assert_awaited_once()
        await mission.close()

    asyncio.run(scenario())


def test_landing_failure_closes_vision_and_reports_failure(snapshot):
    async def scenario():
        mission, landing, _ = build_mission()
        landing.step.side_effect = RuntimeError("camera failed")
        await mission.step(snapshot(0, DroneMode.QLAND))
        await mission.step(snapshot(0.1, DroneMode.QLAND))
        assert mission.current_state_name == "mission_failed"
        landing.stop.assert_awaited_once()
        assert "camera failed" in (await mission.step(snapshot(0.2, DroneMode.QLAND))).description
        await mission.close()

    asyncio.run(scenario())


def test_auto_landing_requires_explicit_item_and_multicopter_state(snapshot):
    async def scenario():
        mission, landing, drone = build_mission(MissionConfiguration(precision_landing_item_seq=7))
        await mission.step(snapshot(0, mission_seq=6, vtol=VtolState.MULTICOPTER))
        assert mission.current_state_name == "idle"
        await mission.step(snapshot(0.1, mission_seq=7))
        assert mission.current_state_name == "idle"
        await mission.step(snapshot(0.2, mission_seq=7, vtol=VtolState.MULTICOPTER))
        assert mission.current_state_name == "vtol_land"
        await mission.step(snapshot(0.3, mission_seq=7, vtol=VtolState.MULTICOPTER))
        landing.start.assert_awaited_once()
        drone.request_mode.assert_not_called()
        await mission.step(snapshot(0.4, mission_seq=7, vtol=VtolState.MULTICOPTER, landed=LandedState.ON_GROUND))
        assert mission.current_state_name == "payload_transfer"
        landing.stop.assert_awaited_once()
        await mission.close()

    asyncio.run(scenario())


def test_auto_without_explicit_landing_item_keeps_vision_off(snapshot):
    async def scenario():
        mission, landing, _ = build_mission()
        await mission.step(snapshot(0, mission_seq=7, vtol=VtolState.MULTICOPTER))
        assert mission.current_state_name == "idle"
        landing.start.assert_not_awaited()
        await mission.close()

    asyncio.run(scenario())


def test_shutdown_closes_active_landing(snapshot):
    async def scenario():
        mission, landing, _ = build_mission()
        await enter_landing(mission, snapshot)
        stop_event = asyncio.Event()
        stop_event.set()
        await mission.run(stop_event)
        landing.stop.assert_awaited_once()

    asyncio.run(scenario())


def test_intermediate_mode_change_between_ticks_restarts_qloiter_dwell(snapshot):
    async def scenario():
        mission, _, drone = build_mission()
        for now in range(5):
            await mission.step(snapshot(now, DroneMode.QLOITER))
        changed = snapshot(5, DroneMode.QLOITER)
        changed.drone_status.mode_since_monotonic_s = 104.9
        await mission.step(changed)
        assert mission.current_state_name == "idle"
        drone.request_mode.assert_not_called()
        await mission.close()

    asyncio.run(scenario())


def test_intermediate_mode_change_after_dwell_prevents_qland_request(snapshot):
    async def scenario():
        mission, _, drone = build_mission()
        await enter_activation(mission, snapshot)
        changed = snapshot(5.2, DroneMode.QLOITER)
        changed.drone_status.mode_since_monotonic_s = 105.1
        await mission.step(changed)
        assert mission.current_state_name == "idle"
        drone.request_mode.assert_not_called()
        await mission.close()

    asyncio.run(scenario())


def test_auto_touchdown_is_retained_when_fc_advances_the_mission_item(snapshot):
    async def scenario():
        mission, landing, _ = build_mission(MissionConfiguration(precision_landing_item_seq=7))
        await mission.step(snapshot(0, mission_seq=7, vtol=VtolState.MULTICOPTER))
        await mission.step(snapshot(0.1, mission_seq=7, vtol=VtolState.MULTICOPTER))
        await mission.step(snapshot(0.2, mission_seq=8, vtol=VtolState.MULTICOPTER, landed=LandedState.ON_GROUND))
        assert mission.current_state_name == "payload_transfer"
        landing.stop.assert_awaited_once()
        await mission.close()

    asyncio.run(scenario())


@pytest.mark.parametrize("landed", [LandedState.UNKNOWN, LandedState.IN_AIR])
def test_unknown_or_stale_airborne_status_never_requests_qland(snapshot, landed):
    async def scenario():
        mission, _, drone = build_mission()
        for now in range(7):
            observation = snapshot(now, DroneMode.QLOITER, landed=landed)
            if landed is LandedState.IN_AIR:
                observation.drone_status.landed_state_timestamp_s = 1
            await mission.step(observation)
        assert mission.current_state_name == "idle"
        drone.request_mode.assert_not_called()
        await mission.close()

    asyncio.run(scenario())
