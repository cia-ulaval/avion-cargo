"""Replay whole visits through the same composition and journal as the companion."""

import asyncio
import json
from dataclasses import replace
from unittest.mock import AsyncMock, Mock

import pytest

from shared.contracts.geometry import Position
from shared.contracts.messages import CommandReceipt, DockingSucceeded, ParkingCompleted
from vtol.application.intervention.operations import ObservedOperation, PayloadEvidence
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
from vtol.infrastructure.persistence.vtol_application_configuration import VtolApplicationConfiguration

DLZ = DlzDeliveryConfiguration(27.9780703, -82.0250184, 45, payload_id="cargo")
PLAN = FlightPlan(
    "flight",
    (
        PlanItem(1, LegKind.TAKEOFF, 0, 0),
        PlanItem(23, LegKind.HOLD, DLZ.latitude_deg, DLZ.longitude_deg),
        PlanItem(24, LegKind.VTOL_TAKEOFF, 0, 0),
        PlanItem(25, LegKind.OTHER, 0, 0),
    ),
)


class Replay:
    def __init__(self, db, sample, dlz=DLZ):
        self.sample = sample
        self.acquired = None
        self.repository = SQLiteInterventionRepository(db)
        self.landing = AsyncMock(spec=PrecisionLanding)
        self.landing.step.side_effect = lambda status, **kw: TargetMeasurement(
            Pose3D(0, 0, 7), status.attitude_timestamp_s
        )
        self.drone = Mock(spec=Drone)
        self.peer = Mock(spec=PayloadPeer, payload_id="cargo")
        self.peer.request_undock.side_effect = lambda target, command_id: CommandReceipt(command_id, True)
        self.peer.request_dock.side_effect = lambda command_id: CommandReceipt(command_id, True)
        self.read = Mock(return_value=PayloadEvidence(True, True, False))
        self.services = MissionServices(self.landing, self.drone, MissionConfiguration(dlz_delivery=dlz), self.peer)
        self.restart()

    def restart(self):
        self.cycle = build_mission_orchestrator(
            MissionContext, self.services, repository=self.repository, operations=ObservedOperation(self.read)
        )

    async def step(
        self,
        t,
        mode=DroneMode.AUTO,
        seq=23,
        *,
        distance=0,
        stale=False,
        ground=False,
        armed=True,
        plan=PLAN,
        events=(),
        rejection=None,
    ):
        now = 100 + t
        status = replace(
            self.sample(),
            mode=mode,
            armed=armed,
            vtol_state=VtolState.MULTICOPTER,
            landed_state=LandedState.ON_GROUND if ground else LandedState.IN_AIR,
            landed_state_timestamp_s=now,
            latitude=DLZ.latitude_deg + distance / 111195,
            longitude=DLZ.longitude_deg,
            position_timestamp_s=now - 3 if stale else now,
            relative_altitude=0 if ground else 7,
            groundspeed_mps=0.05,
            speed=0,
            roll_rad=0,
            pitch_rad=0,
            attitude_timestamp_s=now,
            precision_target_acquired_at_s=self.acquired,
            flight_request_rejected_at_s=rejection,
        )
        cursor = MissionExecutionStatus(current_item_seq=seq, last_updated_monotonic_s=now, plan=plan)
        observations = tuple(PayloadObservation("cargo", event, now) for event in events)
        return await self.cycle.step(MissionContext(status, cursor, observations, now))

    async def land(self, t):
        self.acquired = 100 + t + 0.2
        await self.step(t)
        await self.step(t + 0.1)
        for k in range(2, 25):
            await self.step(t + k / 10, DroneMode.QLOITER)
        assert self.drone.request_mode.call_args.args[0] is DroneMode.QLAND
        await self.step(t + 2.6, DroneMode.QLAND)
        await self.step(t + 3, DroneMode.QLAND, ground=True)
        assert self.cycle.current_state_name == "payload_transfer"
        await self.ground(t + 4)
        await asyncio.sleep(0)
        return self.repository.latest()

    async def ground(self, t, *events):
        return await self.step(t, DroneMode.QLAND, 0, ground=True, armed=False, events=events)

    async def depart(self, t):
        assert self.cycle.current_state_name == "mission_resumption"
        await self.ground(t)
        await self.step(t + 0.1, DroneMode.QLOITER, 0, ground=True, armed=False)
        await self.step(t + 0.2, DroneMode.QLOITER, 24, ground=True, armed=False)
        await self.step(t + 0.3, DroneMode.QLOITER, 24, ground=True)
        await self.step(t + 0.4, DroneMode.AUTO, 24)
        assert self.cycle.current_state_name == "standby"
        assert self.repository.latest().phase is Phase.COMPLETED


@pytest.fixture
def flight(tmp_path, sample_drone_status):
    return Replay(tmp_path / "journal.sqlite", sample_drone_status)


def test_deposit_sends_the_plane_local_parking_target_from_json(tmp_path, sample_drone_status, valid_config_data):
    document = {
        "autolanding": valid_config_data,
        "d3kble": {"devices": [{"device_id": "anchor", "uart_device": "/dev/ttyUSB0"}]},
        "mission": {
            "dlz_delivery": {
                "latitude_deg": DLZ.latitude_deg,
                "longitude_deg": DLZ.longitude_deg,
                "ground_timeout_s": DLZ.ground_timeout_s,
                "payload_id": DLZ.payload_id,
                "parking_target_m": [-0.74, 0.12, 0],
            }
        },
    }
    path = tmp_path / "vtol.json"
    path.write_text(json.dumps(document))
    dlz = VtolApplicationConfiguration.from_file(path).mission.dlz_delivery
    replay = Replay(tmp_path / "journal.sqlite", sample_drone_status, dlz)

    async def scenario():
        record = await replay.land(0)
        replay.peer.request_undock.assert_awaited_once_with(Position(-0.74, 0.12, 0), command_id=record.command_id)
        await replay.cycle.close()

    asyncio.run(scenario())


@pytest.mark.parametrize("between", ["disarmed", "missed_disarm", "restart"])
def test_deposit_and_recovery_on_same_renumbered_plan(flight, between):
    async def scenario():
        first = await flight.land(0)
        assert first.operation is Operation.DEPOSIT
        completed = ParkingCompleted(first.command_id, Position(0, 0, 0))
        await flight.ground(6, completed)
        await flight.depart(7)
        if between == "restart":
            await flight.cycle.close()
            flight.restart()
        flight.read.return_value = PayloadEvidence(False, False, True)
        # Another approach with no evidence of a new sortie is ambiguous.
        await flight.step(10)
        assert flight.read.call_count == 1
        if between == "disarmed":
            await flight.step(20, seq=0, distance=85, ground=True, armed=False)
        else:
            await flight.cycle.step(MissionContext(captured_monotonic_s=115))
            await flight.step(20, seq=1, distance=65)
        second = await flight.land(30)
        assert second.operation is Operation.RECOVERY
        assert second.intervention_id != first.intervention_id
        assert second.command_id != first.command_id
        await flight.ground(35, completed)
        assert flight.cycle.current_state_name == "payload_transfer"
        result = DockingSucceeded(second.command_id)
        await flight.ground(36, result, result)
        await flight.depart(37)
        flight.peer.request_undock.assert_awaited_once_with(Position(0, 0, 0), command_id=first.command_id)
        flight.peer.request_dock.assert_awaited_once_with(command_id=second.command_id)
        assert flight.read.call_count == 2
        assert flight.landing.start.await_count == flight.landing.stop.await_count == 2
        assert flight.repository.latest().transfer is TransferStatus.CONFIRMED
        await flight.cycle.close()

    asyncio.run(scenario())


def test_overflight_starts_tracking_once_without_permission_to_publish_or_land(flight):
    async def scenario():
        await flight.step(0, distance=20, seq=22, stale=True)
        flight.landing.start.assert_not_awaited()
        await flight.step(1, distance=25, seq=22)
        await flight.step(2, distance=35, seq=22)
        await flight.step(3, distance=24, plan=None)
        flight.landing.stop.assert_not_awaited()
        await flight.step(4, distance=42, seq=22)
        flight.landing.start.assert_awaited_once()
        flight.landing.stop.assert_awaited_once()
        flight.landing.step.assert_not_awaited()
        flight.drone.request_mode.assert_not_called()
        assert flight.repository.latest() is None
        await flight.cycle.close()

    asyncio.run(scenario())


def test_crash_after_reservation_reconciles_result_without_resending(flight):
    async def scenario():
        record = await flight.land(0)
        assert record.transfer is TransferStatus.REQUESTED
        await flight.cycle.close()
        flight.restart()
        await flight.ground(5)
        assert flight.repository.latest().transfer is TransferStatus.UNKNOWN
        await flight.ground(6, ParkingCompleted(record.command_id, Position(0, 0, 0)))
        assert flight.repository.latest().transfer is TransferStatus.CONFIRMED
        flight.peer.request_undock.assert_awaited_once()
        await flight.cycle.close()

    asyncio.run(scenario())


@pytest.mark.parametrize("change", [{"plan": replace(PLAN, revision="other")}, {"rejection": 100.15}])
def test_plan_change_or_rejection_ends_control_without_replaying_hover(flight, change):
    async def scenario():
        await flight.step(0)
        await flight.step(0.1)
        result = await flight.step(0.2, DroneMode.QLOITER, **change)
        assert result.status is MissionProgressStatus.FAILED
        assert flight.repository.latest().phase is Phase.INTERRUPTED
        flight.drone.request_mode.assert_called_once()
        flight.drone.release_qloiter_altitude.assert_called_once()
        flight.landing.stop.assert_awaited_once()
        await flight.cycle.close()

    asyncio.run(scenario())


def test_unknown_sensor_does_not_imply_deposit_or_authorize_departure(flight):
    async def scenario():
        flight.read.return_value = PayloadEvidence(None, None, None)
        record = await flight.land(0)
        assert record.operation is Operation.UNKNOWN
        await flight.ground(55)
        flight.peer.request_undock.assert_not_called()
        flight.peer.request_dock.assert_not_called()
        flight.drone.request_ground_arm.assert_not_called()
        assert flight.cycle.current_state_name == "payload_transfer"
        await flight.cycle.close()

    asyncio.run(scenario())


def test_hover_veto_releases_neutral_throttle_and_does_not_claim_manual_control(flight):
    async def scenario():
        flight.drone.request_mode.return_value = False
        await flight.step(0)
        await flight.step(0.1)
        flight.drone.release_qloiter_altitude.assert_called_once()
        assert flight.drone.request_precision_loiter.call_args.args == (False,)
        await flight.step(0.2, DroneMode.QLOITER)
        assert flight.repository.latest().phase is Phase.INTERRUPTED
        flight.drone.request_mode.assert_called_once()
        await flight.cycle.close()

    asyncio.run(scenario())


def test_restart_after_departure_request_never_replays_arm(flight):
    async def scenario():
        record = await flight.land(0)
        await flight.ground(6, ParkingCompleted(record.command_id, Position(0, 0, 0)))
        await flight.ground(7)
        await flight.step(7.1, DroneMode.QLOITER, 0, ground=True, armed=False)
        await flight.step(7.2, DroneMode.QLOITER, 24, ground=True, armed=False)
        assert flight.repository.latest().phase is Phase.MISSION_RESUMPTION
        await flight.cycle.close()
        flight.restart()
        for now in (8, 10, 60):
            progress = await flight.step(now, DroneMode.QLOITER, 24, ground=True, armed=False)
            assert progress.status is MissionProgressStatus.WAITING
        flight.drone.request_ground_arm.assert_called_once()
        flight.peer.request_undock.assert_awaited_once()
        await flight.cycle.close()

    asyncio.run(scenario())


@pytest.mark.parametrize(
    "change",
    [
        {"vision_entry_m": 40, "vision_exit_m": 40},
        {"vision_entry_m": 50, "vision_exit_m": 40},
        {"vision_entry_m": 0},
        {"plan_tolerance_m": float("nan")},
        {"simulated_operation": "first_leg"},
    ],
)
def test_invalid_approach_configuration_is_rejected(change):
    with pytest.raises(ValueError):
        replace(DLZ, **change)


@pytest.mark.parametrize(
    "target",
    ["000", [1, 2], [1, 2, 0, 0], [True, 0, 0], [0, "1", 0], [0, float("nan"), 0], [float("inf"), 0, 0], [1, 2, 3]],
)
def test_parking_target_must_be_a_finite_ground_position(target):
    with pytest.raises(ValueError, match="parking_target_m"):
        replace(DLZ, parking_target_m=target)
