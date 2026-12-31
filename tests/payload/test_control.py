"""Mission composition with an injected sensor API and in-memory wheel and plane endpoints."""

import asyncio
import time
from pathlib import Path
from unittest.mock import AsyncMock

import pytest

from payload.composition import run_controlled_payload
from payload.control import open_vehicle_controller
from payload.domain.motion.zone import SafeZone
from payload.infrastructure.configuration import PayloadRuntimeConfiguration
from shared.contracts.geometry import Position
from shared.contracts.messages import ParkingCompleted, UndockRequest
from shared.contracts.payload_planar_state import PayloadPlanarStateEstimate
from tests.payload.test_composition import FakeNode

ROOT = Path(__file__).resolve().parents[2]
CONFIG = PayloadRuntimeConfiguration.from_file(ROOT / "simulation/config/main_payload_config.json")
ZONE = SafeZone.square_from_plane_pose(0, 0, 0, 0.8153)
pytestmark = pytest.mark.asyncio


class Motor:
    def __init__(self, capabilities):
        self.capabilities = capabilities
        self.commands = []
        self.closed = False

    async def set_surface_velocity(self, speed):
        self.commands.append(speed)

    async def stop(self):
        self.commands.append(0)

    async def close(self):
        self.closed = True


async def test_startup_failure_closes_already_created_drivers(monkeypatch):
    motors = []

    def create(driver, radius, capabilities, **kwargs):
        if len(motors) == 2:
            raise RuntimeError("third actuator unavailable")
        motors.append(Motor(capabilities))
        return motors[-1]

    monkeypatch.setattr("payload.control.create_wheel_actuator", create)
    with pytest.raises(RuntimeError, match="third actuator"):
        async with open_vehicle_controller(CONFIG, None, ZONE, contact=lambda: False):
            pytest.fail("startup should fail")
    assert len(motors) == 2 and all(m.closed for m in motors)


async def test_mission_selects_the_real_control_loop_even_when_timed_simulation_is_configured(monkeypatch):
    motors, receipts, events = [], [], []
    stop = asyncio.Event()

    def create(driver, radius, capabilities, **kwargs):
        motors.append(Motor(capabilities))
        return motors[-1]

    class Peer:
        def __init__(self, *args, **kwargs):
            pass

        async def events(self):
            yield UndockRequest("release", Position(-0.74, 0, 0))
            await stop.wait()

        async def acknowledge_command(self, receipt):
            receipts.append(receipt)

        async def report_operation_event(self, event):
            assert all(m.commands[-1] == 0 for m in motors)
            events.append(event)
            stop.set()

        def close(self):
            pass

    class Source:
        def __init__(self):
            self.count = 0

        def latest_state(self):
            assert receipts and receipts[0].accepted
            self.count += 1
            return PayloadPlanarStateEstimate(
                sequence=self.count,
                published_at_monotonic_ns=time.monotonic_ns(),
                frame_id="vtol_gravity_aligned_frame",
                reference_point="payload_chassis_origin",
                x_m=max(-0.731, -0.137 - 0.1 * (self.count - 1)),
                y_m=0,
                vx_m_s=0,
                vy_m_s=0,
                yaw_rad=0,
                yaw_rate_rad_s=0,
                covariance=((0.0,) * 6,) * 6,
                position_bias_bound_m=(0, 0),
                yaw_bias_bound_rad=0,
                quality="good",
            )

    async def run(app):
        try:
            assert app.runtime.distance_sensor is None
            await asyncio.wait_for(app.run(stop), timeout=4)
        finally:
            app.close()

    monkeypatch.setattr("d3kble.D3KNode", FakeNode)
    monkeypatch.setattr("payload.composition.D3kblePlanePeer", Peer)
    monkeypatch.setattr("payload.composition.run_application", run)
    monkeypatch.setattr("payload.control.create_wheel_actuator", create)
    await run_controlled_payload(CONFIG, Source(), ZONE, contact=lambda: False, approve_entry=AsyncMock())

    assert events == [ParkingCompleted("release", Position(-0.731, 0, 0))]
    assert len(motors) == 3
    assert all(m.closed and any(m.commands) and m.commands[-1] == 0 for m in motors)
