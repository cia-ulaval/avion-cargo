"""Opt-in Gazebo Harmonic drive test. Only the state source and latch are synthetic."""

import asyncio
import os
import time
import xml.etree.ElementTree as ET
from pathlib import Path
from uuid import uuid4

import pytest

from payload.application.motion_controller import MotionController
from payload.application.omni_wheel_controller import OmniWheelController
from payload.domain.motion.geometry import Vec2
from payload.domain.motion.planner import DockingGeometry
from payload.domain.motion.zone import SafeZone
from payload.domain.wheel_actuator import WheelActuatorCapabilities
from payload.infrastructure.configuration import PayloadRuntimeConfiguration
from payload.infrastructure.wheel_actuators import GazeboWheelActuator
from shared.contracts.payload_planar_state import PayloadPlanarStateEstimate

SIMULATION = Path(__file__).resolve().parents[3] / "simulation"
COVARIANCE = tuple(tuple(1e-6 if i == j else 0.0 for j in range(6)) for i in range(6))


def _write_world(path):
    # Keep the project's 1 ms physics, ground, wheel contacts and joint controllers.
    # Remove both radio plugins before loading the scene so no UART is opened.
    scene = ET.parse(SIMULATION / "worlds/payload_manual.sdf")
    world = scene.find("world")
    world.remove(world.find("include"))
    world.remove(world.find("model[@name='manual_controller_d3k']"))
    world.find("physics/real_time_factor").text = "0"
    robot = ET.parse(SIMULATION / "models/payload/model.sdf").find("model")
    robot.remove(robot.find("plugin[@name='d3k_sim::D3kNodeSystem']"))
    ET.SubElement(robot, "pose").text = "-0.745 0.08 0 0 0 0.2"
    world.append(robot)
    scene.write(path)


class GazeboPayload:
    def __init__(self, path):
        import gz.math7  # noqa: F401  # registers pose and quaternion bindings
        import gz.sim8 as sim
        from gz.msgs10.double_pb2 import Double
        from gz.transport13 import Node

        self.sim = sim
        self.double = Double
        self.node = Node()
        self.chassis = None
        self.iteration = 0
        self.fixture = self.sim.TestFixture(str(path))
        self.fixture.on_post_update(self._observe)
        self.fixture.finalize()
        self.server = self.fixture.server()
        wheels = PayloadRuntimeConfiguration.from_file(SIMULATION / "config/main_payload_config.json").wheels
        self.publishers = {w.driver.topic: self.node.advertise(w.driver.topic, self.double) for w in wheels}
        self.commands = {}
        actuators = [
            GazeboWheelActuator(
                w.driver.topic,
                w.transform.radius,
                WheelActuatorCapabilities(w.max_surface_velocity),
                linearizer=w.linearization,
                publisher=self._publish,
            )
            for w in wheels
        ]
        self.drive = OmniWheelController([w.transform for w in wheels], actuators)

    def _publish(self, topic, speed):
        assert self.publishers[topic].publish(self.double(data=speed))
        self.commands[topic] = speed

    def _observe(self, info, ecm):
        if self.chassis is None:
            world = self.sim.World(self.sim.world_entity(ecm))
            model = self.sim.Model(world.model_by_name(ecm, "payload"))
            self.chassis = self.sim.Link(model.link_by_name(ecm, "chassis"))
        self.iteration = info.iterations
        if self.iteration % 50 == 0:
            pose = self.chassis.world_pose(ecm)
            self.position = Vec2(pose.pos().x(), pose.pos().y())
            self.yaw = pose.rot().yaw()

    async def advance(self, seconds):
        steps = round(seconds * 1000)
        assert steps > 0 and steps % 50 == 0
        end = self.iteration + steps
        assert self.server.run(True, steps, False)
        assert self.iteration == end

    def latest_state(self):
        return PayloadPlanarStateEstimate(
            sequence=self.iteration,
            published_at_monotonic_ns=self.iteration * 1_000_000,
            frame_id="vtol_gravity_aligned_frame",
            reference_point="payload_chassis_origin",
            x_m=self.position.x,
            y_m=self.position.y,
            vx_m_s=0.0,
            vy_m_s=0.0,
            yaw_rad=self.yaw,
            yaw_rate_rad_s=0.0,
            covariance=COVARIANCE,
            position_bias_bound_m=(0.0, 0.0),
            yaw_bias_bound_rad=0.0,
            quality="good",
        )

    async def check_stop(self):
        assert self.commands == dict.fromkeys(self.publishers, 0.0)
        stopped_at = self.position
        await self.advance(0.5)
        assert self.position.distance_to(stopped_at) < 0.005


async def _run_cycle(rig):
    await rig.advance(0.5)
    deadline = time.monotonic() + 5
    while not all(pub.has_connections() for pub in rig.publishers.values()):
        assert time.monotonic() < deadline, "Gazebo did not subscribe to the wheel topics"
        await asyncio.sleep(0.01)

    geometry = DockingGeometry()
    latch_enabled = False

    def simulated_contact():
        return latch_enabled and rig.position.distance_to(geometry.pickup) <= 0.008

    controller = MotionController(
        rig,
        rig.drive,
        SafeZone.square_from_plane_pose(0, 0, 0, 0.8153),
        contact=simulated_contact,
        clock=lambda: rig.iteration / 1000,
        sleep=rig.advance,
    )
    start = rig.position
    assert abs(rig.yaw) > 0.15
    result = await controller.move_to(Vec2(-0.68, 0))
    assert result.success, result.failure
    assert rig.position.distance_to(start) > 0.06
    await rig.check_stop()

    result = await controller.approach_gate()
    assert result.success, result.failure
    await rig.check_stop()  # wait for a separate authorization before entering
    assert rig.position.distance_to(geometry.gate) < 0.03
    assert abs(rig.yaw) < 0.1

    latch_enabled = True
    result = await controller.enter_plane()
    assert result.success, result.failure
    assert simulated_contact()
    await rig.check_stop()

    latch_enabled = False
    target = Vec2(-0.74, 0)
    result = await controller.park(target)
    assert result.success, result.failure
    await rig.check_stop()
    assert rig.position.distance_to(target) < 0.03


@pytest.mark.skipif(os.getenv("RUN_GAZEBO_MOTION") != "1", reason="set RUN_GAZEBO_MOTION=1 to run Gazebo")
def test_chassis_moves_aligns_and_stops_between_operations(tmp_path, monkeypatch):
    monkeypatch.setenv("GZ_PARTITION", f"payload-motion-{uuid4().hex}")
    monkeypatch.setenv("GZ_IP", "127.0.0.1")
    path = tmp_path / "payload.sdf"
    _write_world(path)
    rig = GazeboPayload(path)

    async def scenario():
        try:
            await _run_cycle(rig)
        finally:
            await rig.drive.close()

    asyncio.run(scenario())
