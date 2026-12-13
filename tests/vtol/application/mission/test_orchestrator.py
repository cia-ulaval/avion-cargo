import asyncio
from dataclasses import replace
from unittest.mock import AsyncMock, Mock

import pytest

from shared.contracts.geometry import Position
from shared.contracts.messages import CommandReceipt, ParkingCompleted
from vtol.application.intervention.manager import InterventionManager
from vtol.application.intervention.operations import SimulatedOperation
from vtol.application.mission.configuration import DlzDeliveryConfiguration, MissionConfiguration
from vtol.application.mission.context import MissionContext, PayloadObservation
from vtol.application.mission.decisions import MissionProgressStatus
from vtol.application.mission.services import MissionServices, PrecisionLanding
from vtol.composition import build_mission_orchestrator
from vtol.domain.drone import Drone, DroneMode, LandedState, VtolState
from vtol.domain.mission.execution_status import MissionExecutionStatus
from vtol.domain.mission.intervention import Operation, Phase, TransferStatus
from vtol.domain.mission.plan import FlightPlan, LegKind, PlanItem
from vtol.domain.models import Pose3D
from vtol.domain.payload_peer import PayloadPeer
from vtol.domain.tracking import TargetMeasurement
from vtol.infrastructure.persistence.intervention_repository import SQLiteInterventionRepository

PLAN = FlightPlan(
    "dlz",
    (
        PlanItem(1, LegKind.TAKEOFF, 0, 0),
        PlanItem(15, LegKind.HOLD, 27.9780703, -82.0250184),
        PlanItem(16, LegKind.VTOL_TAKEOFF, 0, 0),
        PlanItem(17, LegKind.OTHER, 0, 0),
    ),
)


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
            mission_execution_status=MissionExecutionStatus(
                current_item_seq=mission_seq, last_updated_monotonic_s=now, plan=PLAN
            ),
        )

    return capture


def build_mission(configuration=None, repository=None):
    landing = AsyncMock(spec=PrecisionLanding)
    drone = Mock(spec=Drone)
    drone.request_mode.return_value = True
    services = MissionServices(landing, drone, configuration or MissionConfiguration())
    return build_mission_orchestrator(MissionContext, services, repository=repository), landing, drone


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
        await mission.step(snapshot(10, armed=False))
        assert mission.current_state_name == "return_home"
        await mission.step(snapshot(11, armed=False, landed=LandedState.ON_GROUND))
        assert mission.current_state_name == "idle"
        await mission.step(snapshot(12, landed=LandedState.ON_GROUND))
        assert mission.current_state_name == "plane_takeoff"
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


@pytest.mark.asyncio
async def test_vision_start_failure_is_terminal_and_releases_partial_resources(snapshot):
    mission, landing, drone = build_mission()
    landing.start.side_effect = RuntimeError("startup failed")
    await mission.step(snapshot(0, DroneMode.QLAND))
    failure = await mission.step(snapshot(0.1, DroneMode.QLAND))
    assert failure.status is MissionProgressStatus.FAILED
    assert failure.description == "startup failed"
    assert mission.current_state_name == "mission_failed"
    await mission.step(snapshot(1, DroneMode.QLAND))
    await mission.close()
    landing.start.assert_awaited_once()
    landing.stop.assert_awaited_once()
    landing.step.assert_not_awaited()
    drone.request_mode.assert_not_called()


@pytest.mark.asyncio
async def test_recent_touchdown_before_descent_entry_does_not_end_the_landing(snapshot):
    mission, landing, _ = build_mission()
    await enter_landing(mission, snapshot)
    previous = snapshot(0.2, DroneMode.QLAND, landed=LandedState.ON_GROUND)
    previous.drone_status.landed_state_timestamp_s = 100.05
    await mission.step(previous)
    assert mission.current_state_name == "vtol_land"
    landing.step.assert_awaited_once()
    landing.stop.assert_not_awaited()
    await mission.step(snapshot(0.3, DroneMode.QLAND, landed=LandedState.ON_GROUND))
    assert mission.current_state_name == "payload_transfer"
    landing.stop.assert_awaited_once()
    await mission.close()


@pytest.mark.asyncio
async def test_auto_landing_cannot_use_a_stale_cursor_refreshed_by_a_reached_item(snapshot):
    mission, landing, drone = build_mission(MissionConfiguration(precision_landing_item_seq=7))
    for now in (0, 0.1):
        obs = snapshot(now, mission_seq=7, vtol=VtolState.MULTICOPTER)
        stale = replace(
            obs.mission_execution_status,
            last_updated_monotonic_s=90,
            last_reached_item_seq=6,
            last_reached_monotonic_s=obs.captured_monotonic_s,
        )
        await mission.step(replace(obs, mission_execution_status=stale))
    assert mission.current_state_name == "idle"
    landing.start.assert_not_awaited()
    drone.request_mode.assert_not_called()
    await mission.close()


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


@pytest.mark.asyncio
@pytest.mark.parametrize("dlz", [None, DlzDeliveryConfiguration(27.9780703, -82.0250184, 45)])
async def test_both_profiles_serialize_effects_and_close_once(snapshot, tmp_path, dlz):
    config = MissionConfiguration(dlz_delivery=dlz)
    mission, landing, drone = build_mission(config, SQLiteInterventionRepository(tmp_path / "db") if dlz else None)
    started = asyncio.Event()
    release = asyncio.Event()

    async def publish(status, *, allowed):
        assert allowed()
        started.set()
        await release.wait()

    landing.step.side_effect = publish
    await mission.step(snapshot(0, DroneMode.QLAND))
    publishing = asyncio.create_task(mission.step(snapshot(0.1, DroneMode.QLAND)))
    try:
        await asyncio.wait_for(started.wait(), timeout=1)
        with pytest.raises(RuntimeError, match="already in progress"):
            await mission.step(snapshot(0.2, DroneMode.QLAND))
        with pytest.raises(RuntimeError, match="during a step"):
            await mission.close()
    finally:
        release.set()
        await publishing
        await mission.close()
    await mission.close()
    with pytest.raises(RuntimeError, match="closed"):
        await mission.step(snapshot(1, DroneMode.QLAND))
    landing.stop.assert_awaited_once()
    drone.request_mode.assert_not_called()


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


@pytest.mark.parametrize("confirmation_delay,ground_elapsed", [(10.0, 10.3), (None, 45.0)])
def test_planned_dlz_departs_after_confirmation_or_ground_deadline(
    snapshot, confirmation_delay, ground_elapsed, tmp_path
):
    async def scenario():
        dlz = DlzDeliveryConfiguration(27.9780703, -82.0250184, 45.0, confirmation_delay, simulated_operation="deposit")
        repository = SQLiteInterventionRepository(tmp_path / "db")
        mission, landing, drone = build_mission(MissionConfiguration(dlz_delivery=dlz), repository)
        drone.request_ground_mission_item.return_value = True
        drone.request_ground_arm.return_value = True
        drone.request_precision_loiter.return_value = True
        drone.hold_qloiter_altitude.return_value = True
        landing.step.side_effect = lambda status, **kw: TargetMeasurement(Pose3D(0, 0, 7), status.attitude_timestamp_s)

        def at_dlz(now, mode, *, armed=False, landed=LandedState.ON_GROUND, seq=15):
            observation = snapshot(now, mode, armed=armed, landed=landed, vtol=VtolState.MULTICOPTER, mission_seq=seq)
            status = observation.drone_status
            status.latitude, status.longitude = dlz.latitude_deg, dlz.longitude_deg
            status.relative_altitude = 7 if armed else 0
            status.groundspeed_mps = 0
            status.speed = 0
            status.roll_rad = status.pitch_rad = 0
            status.attitude_timestamp_s = observation.captured_monotonic_s
            status.position_timestamp_s = observation.captured_monotonic_s
            return observation

        await mission.step(at_dlz(0, DroneMode.AUTO, armed=True, landed=LandedState.LANDING))
        await mission.step(at_dlz(0.1, DroneMode.AUTO, armed=True, landed=LandedState.LANDING))
        drone.request_precision_loiter.assert_called_once_with(True, expected_revision="dlz", expected_seq=15)
        drone.request_mode.assert_called_once_with(
            DroneMode.QLOITER,
            expected_modes=(DroneMode.AUTO,),
            expected_revision="dlz",
            expected_mission_seq=15,
            expected_armed=True,
        )
        for tick in range(2, 24):
            await mission.step(at_dlz(tick / 10, DroneMode.QLOITER, armed=True, landed=LandedState.IN_AIR))
        assert drone.request_mode.call_count == 1  # A visual measurement alone does not confirm estimator lock.
        for tick in range(24, 46):
            observation = at_dlz(tick / 10, DroneMode.QLOITER, armed=True, landed=LandedState.IN_AIR)
            observation.drone_status.precision_target_acquired_at_s = 102.4
            await mission.step(observation)
        drone.request_mode.assert_called_with(
            DroneMode.QLAND,
            expected_modes=(DroneMode.QLOITER,),
            expected_revision="dlz",
            expected_mission_seq=15,
            expected_armed=True,
        )
        descent = at_dlz(4.6, DroneMode.QLAND, armed=True, landed=LandedState.LANDING)
        descent.drone_status.precision_target_acquired_at_s = 102.4
        await mission.step(descent)
        landing.step.assert_awaited()
        await mission.step(at_dlz(5, DroneMode.QLAND, armed=True))
        landing.stop.assert_awaited_once()
        await mission.step(at_dlz(5.1, DroneMode.QLAND, seq=0, armed=True))
        assert mission.current_state_name == "payload_transfer"
        await mission.step(at_dlz(5.2, DroneMode.QLAND, seq=0))
        departure_time = 5 + ground_elapsed
        await mission.step(at_dlz(departure_time - 0.2, DroneMode.QLAND, seq=0))
        assert drone.request_mode.call_count == 2
        drone.request_ground_arm.assert_not_called()

        if confirmation_delay is None:
            stale = at_dlz(departure_time, DroneMode.QLAND, seq=0)
            stale.drone_status.position_timestamp_s = None
            await mission.step(stale)
            assert drone.request_mode.call_count == 2
            departure_time += 0.1
        await mission.step(at_dlz(departure_time, DroneMode.QLAND, seq=0))
        if mission.current_state_name == "mission_resumption" and drone.request_mode.call_count == 2:
            await mission.step(at_dlz(departure_time + 0.01, DroneMode.QLAND, seq=0))
        drone.request_mode.assert_called_with(
            DroneMode.QLOITER,
            expected_modes=(DroneMode.QLAND,),
            expected_revision="dlz",
            expected_mission_seq=0,
            expected_armed=False,
        )
        await mission.step(at_dlz(departure_time + 0.1, DroneMode.QLOITER, seq=0))
        drone.request_ground_mission_item.assert_called_once_with(16, expected_revision="dlz", expected_seq=0)
        await mission.step(at_dlz(departure_time + 0.2, DroneMode.QLOITER, seq=16))
        drone.request_ground_arm.assert_called_once_with(True, expected_revision="dlz", expected_seq=16)
        await mission.step(at_dlz(departure_time + 0.3, DroneMode.QLOITER, seq=16, armed=True))
        drone.request_mode.assert_called_with(
            DroneMode.AUTO,
            expected_modes=(DroneMode.QLOITER,),
            expected_revision="dlz",
            expected_mission_seq=16,
            expected_armed=True,
        )
        await mission.step(at_dlz(departure_time + 0.4, DroneMode.AUTO, seq=16, armed=True))
        assert mission.current_state_name == "mission_resumption"
        await mission.step(at_dlz(departure_time + 0.5, DroneMode.AUTO, seq=16, armed=True, landed=LandedState.TAKEOFF))
        assert mission.current_state_name == "standby"
        assert repository.latest().phase is Phase.COMPLETED
        landing.stop.assert_awaited_once()
        # Do not re-open on departure, even if the same hold item reappears.
        await mission.step(at_dlz(departure_time + 1, DroneMode.AUTO, armed=True, landed=LandedState.IN_AIR))
        landing.start.assert_awaited_once()
        # A new initial takeoff after an observation gap is enough, without waiting for RTB disarm.
        await mission.step(MissionContext(captured_monotonic_s=200))
        new_flight = snapshot(120, DroneMode.TAKEOFF, mission_seq=1)
        new_flight.drone_status.position_timestamp_s = new_flight.captured_monotonic_s
        await mission.step(new_flight)
        await mission.step(at_dlz(160, DroneMode.AUTO, armed=True, landed=LandedState.IN_AIR))
        assert mission.current_state_name == "precision_landing"
        assert landing.start.await_count == 2
        await mission.close()

    asyncio.run(scenario())


def test_manual_qland_does_not_restart_the_advanced_mission(snapshot, tmp_path):
    async def scenario():
        config = MissionConfiguration(
            precision_landing_item_seq=15, dlz_delivery=DlzDeliveryConfiguration(27.9780703, -82.0250184, 45.0)
        )
        mission, landing, drone = build_mission(config, SQLiteInterventionRepository(tmp_path / "db"))
        await mission.step(snapshot(0, DroneMode.QLAND))
        await mission.step(snapshot(0.1, DroneMode.QLAND))
        landing.step.assert_awaited_once()
        await mission.step(snapshot(1, DroneMode.QLAND, landed=LandedState.ON_GROUND, armed=False, mission_seq=15))
        assert mission.current_state_name == "standby"
        await mission.step(snapshot(60, DroneMode.QLAND, landed=LandedState.ON_GROUND, armed=False, mission_seq=15))
        landing.start.assert_awaited_once()
        drone.request_mode.assert_not_called()
        drone.request_ground_arm.assert_not_called()
        await mission.close()

    asyncio.run(scenario())


def test_dlz_ignores_unrelated_confirmation_and_retries_a_guarded_departure(snapshot, tmp_path):
    async def scenario():
        config = MissionConfiguration(
            precision_landing_item_seq=15,
            dlz_delivery=DlzDeliveryConfiguration(27.9780703, -82.0250184, 45, payload_id="cargo"),
        )
        drone = Mock(spec=Drone)
        drone.request_mode.side_effect = [False, True]
        peer = Mock(spec=PayloadPeer, payload_id="cargo")
        peer.request_undock.side_effect = lambda target, command_id: CommandReceipt(command_id, accepted=True)
        services = MissionServices(AsyncMock(spec=PrecisionLanding), drone, config, peer)
        repository = SQLiteInterventionRepository(tmp_path / "db")
        manager = InterventionManager(repository, SimulatedOperation(Operation.DEPOSIT), "cargo")
        manager.begin("dlz")
        manager.touchdown(100, 44)  # One second elapsed before the first snapshot after reboot.
        state = build_mission_orchestrator(MissionContext, services, repository=repository)

        def ground(now, events=()):
            observation = snapshot(now, DroneMode.QLAND, armed=False, landed=LandedState.ON_GROUND, mission_seq=0)
            status = observation.drone_status
            status.latitude, status.longitude = 27.9780703, -82.0250184
            status.groundspeed_mps = 0
            status.position_timestamp_s = observation.captured_monotonic_s
            return replace(observation, payload_observations=events)

        await state.step(ground(1))
        await asyncio.sleep(0)
        peer.request_undock.assert_awaited_once()
        unrelated = PayloadObservation("another payload", ParkingCompleted("deposit", Position(0, 0, 0)), 111)
        previous = PayloadObservation("cargo", ParkingCompleted("previous deposit", Position(0, 0, 0)), 111)
        await state.step(ground(44.9, (unrelated, previous)))
        drone.request_mode.assert_not_called()
        late = PayloadObservation("cargo", ParkingCompleted(repository.latest().command_id, Position(0, 0, 0)), 145)
        await state.step(ground(45, (late,)))
        assert repository.latest().transfer is TransferStatus.TIMED_OUT
        await state.step(ground(45.1, (late,)))
        await state.step(ground(45.2, (late,)))
        assert drone.request_mode.call_count == 2
        drone.request_mode.assert_called_with(
            DroneMode.QLOITER,
            expected_modes=(DroneMode.QLAND,),
            expected_revision="dlz",
            expected_mission_seq=0,
            expected_armed=False,
        )
        drone.request_ground_arm.assert_not_called()
        await state.close()

    asyncio.run(scenario())
