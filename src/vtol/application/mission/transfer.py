"""Correlate payload receipts and completion events with the durable command reservation."""

import asyncio

from loguru import logger

from shared.contracts.geometry import Position
from shared.contracts.messages import CommandReceipt, DockingAborted, DockingSucceeded, ParkingAborted, ParkingCompleted
from vtol.application.mission.context import MissionContext
from vtol.domain.mission.intervention import Intervention, Operation, TransferStatus
from vtol.domain.payload_peer import PayloadPeer


class TransferService:
    def __init__(
        self,
        peer: PayloadPeer | None,
        simulated_confirmation_s: float | None,
        *,
        parking_target_m: tuple[float, float, float] | None = None,
    ):
        self._peer = peer
        self._delay = simulated_confirmation_s
        self._parking_target = Position(*parking_target_m) if parking_target_m is not None else Position(0, 0, 0)
        self._request: asyncio.Task[CommandReceipt] | None = None
        self._started: float | None = None

    def start(self, record: Intervention, now: float) -> None:
        if self._started is not None or record.command_id is None:
            raise RuntimeError("Transfer already started or missing command reservation")
        self._started = now
        if record.payload_id is None:
            return  # local simulation only
        if self._peer is None or self._peer.payload_id != record.payload_id:
            raise RuntimeError("Expected payload is not connected")
        if record.operation is Operation.DEPOSIT:
            request = self._peer.request_undock(self._parking_target, command_id=record.command_id)
        elif record.operation is Operation.RECOVERY:
            request = self._peer.request_dock(command_id=record.command_id)
        else:
            raise RuntimeError("Unknown transfer operation")
        self._request = asyncio.create_task(request, name="dlz-payload-request")

    def observe(self, record: Intervention, snapshot: MissionContext, deadline: float) -> TransferStatus:
        result = record.transfer
        if result in (
            TransferStatus.CONFIRMED,
            TransferStatus.REJECTED,
            TransferStatus.ABORTED,
            TransferStatus.TIMED_OUT,
        ):
            return result
        now = snapshot.captured_monotonic_s
        if self._request is not None and self._request.done():
            task, self._request = self._request, None
            try:
                receipt = task.result()
                if receipt.command_id != record.command_id:
                    return TransferStatus.UNKNOWN
                if not receipt.accepted:
                    return TransferStatus.REJECTED
                result = TransferStatus.ACCEPTED
            except Exception as error:
                logger.warning("Transfer receipt unavailable: {}", error)
                result = TransferStatus.UNKNOWN

        if record.payload_id is None and self._started is not None and self._delay is not None:
            due = self._started + self._delay
            if due < deadline and now >= due:
                return TransferStatus.CONFIRMED
        elif record.command_id and result in (TransferStatus.ACCEPTED, TransferStatus.UNKNOWN):
            success, failure = (
                (ParkingCompleted, ParkingAborted)
                if record.operation is Operation.DEPOSIT
                else (DockingSucceeded, DockingAborted)
            )
            for observation in snapshot.payload_observations:
                event = observation.event
                if (
                    observation.payload_id == record.payload_id
                    and isinstance(event, (success, failure))
                    and event.command_id == record.command_id
                    and (self._started is None or self._started <= observation.received_monotonic_s)
                    and observation.received_monotonic_s <= now
                    and observation.received_monotonic_s < deadline
                ):
                    return TransferStatus.CONFIRMED if isinstance(event, success) else TransferStatus.ABORTED
        return TransferStatus.TIMED_OUT if now >= deadline else result

    async def close(self) -> None:
        if self._request is not None:
            self._request.cancel()
            await asyncio.gather(self._request, return_exceptions=True)
            self._request = None
        self._started = None
