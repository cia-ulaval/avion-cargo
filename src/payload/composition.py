from __future__ import annotations

import os
from collections.abc import Awaitable
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Callable

from loguru import logger

from payload.application.controlled_transfers import ControlledTransfers
from payload.application.runtime import PayloadApplicationRuntime
from payload.application.transfers import TransferPort
from payload.control import open_vehicle_controller
from payload.domain.motion.geometry import Vec2
from payload.domain.motion.zone import SafeZone
from payload.infrastructure.configuration import PayloadRuntimeConfiguration
from payload.infrastructure.d3kble import D3kbleDistanceSensor, D3kblePlanePeer
from payload.infrastructure.simulated_transfers import SimulatedTransfers
from shared.application import run_application
from shared.contracts.payload_planar_state import StateEstimateSource
from shared.infrastructure.d3kble import D3kbleMessageRouter


@dataclass(slots=True)
class PayloadApplication:
    """Own the mission payload's D3K resources and application runtime."""

    node: Any
    router: D3kbleMessageRouter
    plane_peer: D3kblePlanePeer
    distance_sensor: D3kbleDistanceSensor
    runtime: PayloadApplicationRuntime
    _closed: bool = field(default=False, init=False, repr=False)

    async def run(self, stop_event) -> None:
        await self.runtime.run(stop_event)

    def close(self) -> None:
        """Close mission adapters before the D3K resources they depend on."""
        if self._closed:
            return
        self._closed = True

        for close_resource in (
            self.plane_peer.close,
            self.router.close,
            self.node.ble.stop_ble,
            self.node.close,
        ):
            try:
                close_resource()
            except Exception:
                logger.exception("Could not close a payload application resource cleanly")


def build_payload_application(
    config: PayloadRuntimeConfiguration,
    *,
    node_factory: Callable[..., Any] | None = None,
    transfers: TransferPort | None = None,
) -> PayloadApplication:
    """Build the mission-oriented payload application and its owned resources."""
    if node_factory is None:
        try:
            from d3kble import D3KNode
        except ImportError as exc:
            raise RuntimeError("The d3kble package is required. Install the vehicle runtime dependencies.") from exc
        node_factory = D3KNode

    node = node_factory(config.uart_device, baudrate=config.baudrate)
    router: D3kbleMessageRouter | None = None
    plane_peer: D3kblePlanePeer | None = None
    ble_start_attempted = False

    try:
        node.start()
        node.wait_until_ready(timeout=config.ready_timeout_s)

        ble_start_attempted = True
        node.ble.start_ble()

        uwb_overrides = config.uwb_overrides
        if uwb_overrides:
            node.config.set_desired(uwb_overrides)
            node.config.set_mode("manual")
            result = node.config.reconcile(approve=True)
            if not result.get("success", False):
                raise RuntimeError(f"Payload D3K did not apply its UWB overrides: {result}")

        router = D3kbleMessageRouter(node)
        distance_sensor = D3kbleDistanceSensor(
            node,
            anchor_id_by_target_id=config.anchor_id_by_target_id,
        )
        plane_peer = D3kblePlanePeer(
            node,
            router,
            plane_peer_id=config.plane_peer_id,
        )
        # External positioning owns its range streams. Only the legacy runtime
        # without a controller consumes the raw diagnostic feed.
        diagnostic_sensor = distance_sensor if transfers is None else None
        if transfers is None and (
            config.simulated_undock_confirmation_s is not None or config.simulated_dock_confirmation_s is not None
        ):
            transfers = SimulatedTransfers(
                Path(os.environ.get("PAYLOAD_SIMULATION_DB", "data/simulated-transfers.sqlite3")),
                config.payload_id,
                undock_s=config.simulated_undock_confirmation_s,
                dock_s=config.simulated_dock_confirmation_s,
            )
        runtime = PayloadApplicationRuntime(plane_peer, diagnostic_sensor, transfers=transfers)
        return PayloadApplication(node, router, plane_peer, distance_sensor, runtime)
    except BaseException:
        if plane_peer is not None:
            try:
                plane_peer.close()
            except Exception:
                logger.exception("Could not close the payload plane peer after startup failure")
        if router is not None:
            try:
                router.close()
            except Exception:
                logger.exception("Could not close the payload D3K router after startup failure")
        if ble_start_attempted:
            try:
                node.ble.stop_ble()
            except Exception:
                logger.exception("Could not stop payload BLE after startup failure")
        try:
            node.close()
        except Exception:
            logger.exception("Could not close payload D3K node after startup failure")
        raise


async def run_controlled_payload(
    config: PayloadRuntimeConfiguration,
    source: StateEstimateSource,
    zone: SafeZone,
    *,
    contact: Callable[[], bool],
    approve_entry: Callable[[str], Awaitable[bool]],
    other_payload: Vec2 | None = None,
    transfer_timeout_s: float = 45.0,
) -> None:
    """Run D3K mission commands against a live state source, never the timer simulator."""
    async with open_vehicle_controller(
        config, source, zone, contact=contact, other_payload=other_payload
    ) as controller:
        transfers = ControlledTransfers(controller, approve_entry, timeout_s=transfer_timeout_s)
        await run_application(build_payload_application(config, transfers=transfers))
