from __future__ import annotations

import asyncio
from collections import deque

from loguru import logger

from payload.domain.docking.plane_peer import PlanePeer
from payload.domain.positioning.distance_sensor import DistanceSensor
from payload.domain.positioning.events import DistanceFailure, DistanceSample
from shared.contracts.messages import (
    CommandReceipt,
    DLZStateUpdated,
    DockRequest,
    FailureReason,
    ParkingCompleted,
    PayloadStatusReport,
    PayloadStatusRequested,
    PlaneHeadingUpdated,
    UndockRequest,
)
from shared.contracts.payload_state import DockingLatchState, PayloadState, PayloadStatus


class PayloadApplicationRuntime:
    """
    Consume D3Kble events.
    """

    def __init__(
        self,
        plane_peer: PlanePeer,
        distance_sensor: DistanceSensor,
        *,
        simulated_undock_confirmation_s: float | None = None,
    ):
        self.plane_peer = plane_peer
        self.distance_sensor = distance_sensor
        self._simulated_undock_confirmation_s = simulated_undock_confirmation_s
        self._simulated_requests: deque[str] = deque(maxlen=32)

    async def run(self, stop_event: asyncio.Event) -> None:
        async with asyncio.TaskGroup() as group:
            plane_task = group.create_task(self._consume_plane_events(group, stop_event), name="payload-plane-events")
            distance_task = group.create_task(self._consume_distance_events(), name="payload-distance-events")
            await stop_event.wait()
            plane_task.cancel()
            distance_task.cancel()

    async def _consume_plane_events(self, group: asyncio.TaskGroup, stop_event: asyncio.Event) -> None:
        async for event in self.plane_peer.events():
            if isinstance(event, UndockRequest) and self._simulated_undock_confirmation_s is not None:
                await self.plane_peer.acknowledge_command(CommandReceipt(event.command_id, accepted=True))
                if event.command_id not in self._simulated_requests:
                    self._simulated_requests.append(event.command_id)
                    group.create_task(
                        self._confirm_simulated_undock(event, stop_event), name="payload-simulated-undock"
                    )
            elif isinstance(event, (DockRequest, UndockRequest)):
                await self._reject_unsupported_command(event)
            elif isinstance(event, PayloadStatusRequested):
                await self._report_unknown_status(event)
            elif isinstance(event, PlaneHeadingUpdated):
                logger.debug("Received plane heading update: {}", event.heading)
            elif isinstance(event, DLZStateUpdated):
                logger.debug("Received DLZ snapshot revision {}", event.state.revision)
            else:
                logger.warning("Ignoring unsupported plane event: {}", event)

    async def _confirm_simulated_undock(self, command: UndockRequest, stop_event: asyncio.Event) -> None:
        try:
            await asyncio.wait_for(stop_event.wait(), timeout=self._simulated_undock_confirmation_s)
        except TimeoutError:
            try:
                await self.plane_peer.report_operation_event(
                    ParkingCompleted(command.command_id, command.target_position)
                )
                logger.info("Simulated payload deposit confirmed for {}", command.command_id)
            except Exception:
                logger.exception("Could not send the simulated payload confirmation for {}", command.command_id)

    async def _consume_distance_events(self) -> None:
        async for event in self.distance_sensor.events():
            if isinstance(event, DistanceSample):
                logger.debug(
                    "UWB distance to %s: %.3f m (sequence %s)",
                    event.anchor_id,
                    event.distance_m,
                    event.sequence,
                )
            elif isinstance(event, DistanceFailure):
                logger.warning("UWB range to %s failed: %s", event.anchor_id, event.reason.message)
            else:
                logger.warning("Ignoring unsupported distance event: {}", event)

    async def _reject_unsupported_command(self, command: DockRequest | UndockRequest) -> None:
        receipt = CommandReceipt(
            command_id=command.command_id,
            accepted=False,
            rejection_reason=FailureReason(
                code="not_implemented",
                message="This operation is not implemented in this application version.",
            ),
        )
        await self.plane_peer.acknowledge_command(receipt)
        logger.info("Rejected unsupported payload command {}", command.command_id)

    async def _report_unknown_status(self, request: PayloadStatusRequested) -> None:
        report = PayloadStatusReport(
            state=PayloadState(PayloadStatus.UNKNOWN, DockingLatchState.UNKNOWN),
            position=None,
            sequence=0,
        )
        await self.plane_peer.respond_status_request(request.request_id, report)
