"""Compose the high-level vehicle interface independently of the mission and sensor implementations."""

from __future__ import annotations

from collections.abc import AsyncIterator, Callable
from contextlib import AsyncExitStack, asynccontextmanager

from payload.application.motion_controller import MotionController
from payload.application.omni_wheel_controller import OmniWheelController
from payload.application.vehicle_control import VehicleController
from payload.domain.motion.follower import FollowerConfig
from payload.domain.motion.geometry import Vec2
from payload.domain.motion.planner import DockingGeometry
from payload.domain.motion.zone import SafeZone
from payload.domain.wheel_actuator import WheelActuatorCapabilities
from payload.infrastructure.configuration import PayloadRuntimeConfiguration
from payload.infrastructure.wheel_actuators import create_wheel_actuator
from shared.contracts.payload_planar_state import StateEstimateSource


@asynccontextmanager
async def open_vehicle_controller(
    config: PayloadRuntimeConfiguration,
    source: StateEstimateSource,
    zone: SafeZone,
    *,
    contact: Callable[[], bool],
    other_payload: Vec2 | None = None,
    geometry: DockingGeometry = DockingGeometry(),
    follower: FollowerConfig = FollowerConfig(),
) -> AsyncIterator[VehicleController]:
    """Own the configured wheel drivers, including cleanup on partial startup."""
    config.validate()
    if len(config.wheels) < 3:
        raise ValueError("vehicle control requires at least three wheels")
    async with AsyncExitStack() as startup:
        actuators = []
        for wheel in config.wheels:
            actuator = create_wheel_actuator(
                wheel.driver,
                wheel.transform.radius,
                WheelActuatorCapabilities(wheel.max_surface_velocity),
                linearizer=wheel.linearization,
            )
            startup.push_async_callback(actuator.close)
            actuators.append(actuator)
        drive = OmniWheelController([wheel.transform for wheel in config.wheels], actuators)
        startup.pop_all()  # Ownership passes to the drive, which stops all motors before closing any.
    try:
        await drive.stop()
        yield MotionController(
            source, drive, zone, contact=contact, other_payload=other_payload, geometry=geometry, config=follower
        )
    finally:
        await drive.close()
