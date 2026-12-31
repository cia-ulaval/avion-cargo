import asyncio
from unittest.mock import AsyncMock

import pytest

from payload.application.controlled_transfers import ControlledTransfers
from payload.application.vehicle_control import MotionResult, VehicleController
from payload.domain.motion.geometry import Vec2
from shared.contracts.geometry import Position
from shared.contracts.messages import (
    DockingAborted,
    DockingSucceeded,
    DockRequest,
    ParkingAborted,
    ParkingCompleted,
    UndockRequest,
)

pytestmark = pytest.mark.asyncio
DOCK = DockRequest("dock")
PARK = UndockRequest("park", Position(-0.74, 0.0, 0.0))


@pytest.fixture
def controller():
    vehicle = AsyncMock(spec=VehicleController)
    vehicle.approach_gate.return_value = MotionResult(Vec2(-0.576, 0.0))
    vehicle.enter_plane.return_value = MotionResult()
    vehicle.park.return_value = MotionResult(Vec2(-0.729, 0.001))
    return vehicle


async def test_dock_reservation_is_idempotent_even_with_simultaneous_result_readers(controller):
    async def authorize(command_id):
        assert command_id == DOCK.command_id
        controller.approach_gate.assert_awaited_once()
        controller.enter_plane.assert_not_awaited()
        return True

    transfers = ControlledTransfers(controller, authorize)
    transfer = await transfers.reserve(DOCK)
    assert transfer.receipt.accepted
    controller.approach_gate.assert_not_awaited()
    assert (await transfers.reserve(PARK)).receipt.rejection_reason.code == "busy"
    conflict = await transfers.reserve(UndockRequest(DOCK.command_id, PARK.target_position))
    assert conflict.receipt.rejection_reason.code == "conflict"
    duplicate = await transfers.reserve(DOCK)
    assert await asyncio.gather(transfer.result(), duplicate.result()) == [DockingSucceeded("dock")] * 2
    assert await (await transfers.reserve(DOCK)).result() == DockingSucceeded("dock")
    controller.enter_plane.assert_awaited_once()


async def test_reject_gate_permission_without_starting_entry(controller):
    transfers = ControlledTransfers(controller, AsyncMock(return_value=False))
    event = await (await transfers.reserve(DOCK)).result()
    assert isinstance(event, DockingAborted) and event.reason.code == "entry_denied"
    controller.enter_plane.assert_not_awaited()
    controller.stop.assert_awaited_once()


@pytest.mark.parametrize("stage", ["approach_gate", "enter_plane", "park"])
async def test_failed_motion_preserves_failure_and_command_id(controller, stage):
    getattr(controller, stage).return_value = MotionResult.failed("position_lost", "no pose")
    transfers = ControlledTransfers(controller, AsyncMock(return_value=True))
    command = PARK if stage == "park" else DOCK
    event = await (await transfers.reserve(command)).result()
    assert isinstance(event, ParkingAborted if stage == "park" else DockingAborted)
    assert event.reason.code == "position_lost" and event.command_id == command.command_id


async def test_parking_returns_the_measured_final_position(controller):
    transfers = ControlledTransfers(controller, AsyncMock())
    for goal in (Position(1, 2, 3), Position(float("nan"), 2, 0)):
        invalid = await transfers.reserve(UndockRequest("invalid", goal))
        assert not invalid.receipt.accepted and invalid.result is None
    assert await (await transfers.reserve(PARK)).result() == ParkingCompleted("park", Position(-0.729, 0.001, 0.0))
    controller.park.assert_awaited_once_with(Vec2(-0.74, 0.0))


async def test_timeout_while_waiting_for_gate_stops_vehicle_and_releases_reservation(controller):
    async def never_approved(key):
        await asyncio.Future()

    transfers = ControlledTransfers(controller, never_approved, timeout_s=0.02)
    event = await (await transfers.reserve(DOCK)).result()
    assert isinstance(event, DockingAborted) and event.reason.code == "transfer_timeout"
    controller.stop.assert_awaited_once()
    assert (await transfers.reserve(PARK)).receipt.accepted


async def test_cancelled_transfer_cannot_be_replayed(controller):
    waiting = asyncio.Event()

    async def wait_for_approval(key):
        waiting.set()
        await asyncio.Future()

    transfers = ControlledTransfers(controller, wait_for_approval)
    transfer = await transfers.reserve(DOCK)
    task = asyncio.create_task(transfer.result())
    await waiting.wait()
    task.cancel()
    with pytest.raises(asyncio.CancelledError):
        await task
    assert (await transfer.result()).reason.code == "cancelled"
    controller.stop.assert_awaited_once()
    controller.enter_plane.assert_not_awaited()
