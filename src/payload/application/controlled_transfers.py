"""Execute mission requests through the vehicle interface, without access to sensor internals."""

from __future__ import annotations

import asyncio
from collections.abc import Awaitable, Callable

from loguru import logger

from payload.application.transfers import Transfer
from payload.application.vehicle_control import VehicleController
from payload.domain.motion.geometry import Vec2, require_finite
from shared.contracts.geometry import Position
from shared.contracts.messages import (
    CommandReceipt,
    DockingAborted,
    DockingSucceeded,
    DockRequest,
    FailureReason,
    ParkingAborted,
    ParkingCompleted,
    PayloadOperationEvent,
    UndockRequest,
)


class ControlledTransfers:
    """Reserve immediately, start only after acknowledgment and execute once per process.

    The gate callback must obtain authorization for this command, after the chassis stops.
    A failed request cannot turn into a timed success.
    """

    def __init__(
        self,
        controller: VehicleController,
        approve_entry: Callable[[str], Awaitable[bool]],
        *,
        timeout_s: float = 45.0,
    ):
        require_finite(timeout_s=timeout_s)
        if timeout_s <= 0:
            raise ValueError("transfer timeout must be positive")
        self._controller = controller
        self._approve_entry = approve_entry
        self._timeout_s = timeout_s
        self._commands: dict[str, tuple[DockRequest | UndockRequest, Transfer]] = {}
        self._busy = False

    async def reserve(self, command: DockRequest | UndockRequest) -> Transfer:
        key = command.command_id

        def reject(code: str, message: str) -> Transfer:
            return Transfer(CommandReceipt(key, False, FailureReason(code, message)))

        if key in self._commands:
            previous, transfer = self._commands[key]
            if previous != command:
                return reject("conflict", "Command id already reserved for a different operation.")
            return transfer
        if self._busy:
            return reject("busy", "Another vehicle operation is pending.")
        if isinstance(command, UndockRequest):
            target = command.target_position
            try:
                require_finite(x=target.x, y=target.y, z=target.z)
            except ValueError:
                return reject("invalid_target", "Parking requires finite coordinates.")
            if target.z != 0:
                return reject("invalid_target", "Parking targets must be in the aircraft XY plane.")

        # Multiple receipts may refer to the same transfer. Serialize concurrent
        # result readers and keep its terminal event for later retransmissions.
        lock = asyncio.Lock()
        event: PayloadOperationEvent | None = None

        async def result() -> PayloadOperationEvent:
            nonlocal event
            async with lock:
                if event is None:
                    try:
                        event = await self._execute(command)
                    except asyncio.CancelledError:
                        event = _aborted(command, FailureReason("cancelled", "The operation was cancelled."))
                        raise
                    finally:
                        self._busy = False
                return event

        transfer = Transfer(CommandReceipt(key, True), result)
        self._commands[key] = command, transfer
        self._busy = True
        return transfer

    async def _execute(self, command: DockRequest | UndockRequest) -> PayloadOperationEvent:
        try:
            async with asyncio.timeout(self._timeout_s):
                if isinstance(command, UndockRequest):
                    target = command.target_position
                    result = await self._controller.park(Vec2(target.x, target.y))
                    if result.failure:
                        return ParkingAborted(command.command_id, result.failure)
                    if result.position is None:
                        return _aborted(command, FailureReason("position_lost", "No final parking position."))
                    return ParkingCompleted(command.command_id, Position(result.position.x, result.position.y, 0.0))

                approach = await self._controller.approach_gate()
                if approach.failure:
                    return DockingAborted(command.command_id, approach.failure)
                if await self._approve_entry(command.command_id) is not True:
                    await self._controller.stop()
                    return _aborted(command, FailureReason("entry_denied", "Entry was not authorized at the gate."))
                entry = await self._controller.enter_plane()
                if entry.failure:
                    return DockingAborted(command.command_id, entry.failure)
                return DockingSucceeded(command.command_id)
        except asyncio.CancelledError:
            try:
                await self._controller.stop()
            except Exception:
                logger.exception("Could not stop vehicle while cancelling {}", command.command_id)
            raise
        except TimeoutError:
            failure = FailureReason("transfer_timeout", "The operation exceeded the mission deadline.")
        except Exception:
            logger.exception("Could not complete payload transfer {}", command.command_id)
            failure = FailureReason("control_failed", "Vehicle control or entry authorization failed.")
        try:
            await self._controller.stop()
        except Exception:
            logger.exception("Wheel stop failed after transfer error")
            failure = FailureReason("stop_failed", "Could not confirm the wheel stop.")
        return _aborted(command, failure)


def _aborted(command: DockRequest | UndockRequest, failure: FailureReason) -> ParkingAborted | DockingAborted:
    if isinstance(command, UndockRequest):
        return ParkingAborted(command.command_id, failure)
    return DockingAborted(command.command_id, failure)
