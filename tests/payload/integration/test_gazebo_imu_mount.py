"""Opt-in test of the SDF sensors, ROS bridge and chassis-frame measurements."""

import asyncio
import json
import os
import signal
import subprocess
import xml.etree.ElementTree as ET
from contextlib import contextmanager
from pathlib import Path
from uuid import uuid4

import numpy as np
import pytest

from payload.domain.imu.measurements import AccelerometerSample, GyroscopeSample, MagnetometerSample
from payload.domain.imu.mount import ImuCompensator
from payload.infrastructure.imu import create_imu_sensor, parse_imu_configuration

ROOT = Path(__file__).resolve().parents[3]
SIMULATION = ROOT / "simulation"


def _write_world(path, mount):
    # Keep the project's magnetic field, gravity, physics, chassis and both sensors.
    # Constrain the chassis to pure yaw to obtain a known acceleration at the IMU.
    scene = ET.parse(SIMULATION / "worlds/payload_manual_trilateration.sdf")
    world = scene.find("world")
    for child in list(world):
        if child.tag == "plugin" and child.get("name") in {
            "gz::sim::systems::Physics",
            "gz::sim::systems::Imu",
            "gz::sim::systems::Magnetometer",
        }:
            continue
        if child.tag not in {"physics", "spherical_coordinates", "gravity", "magnetic_field"}:
            world.remove(child)
    model = ET.SubElement(world, "model", name="payload")
    chassis = ET.parse(SIMULATION / "models/payload/model.sdf").find("model/link[@name='chassis']")
    model.append(chassis)
    for name in ("payload_imu", "payload_magnetometer"):
        chassis.find(f"sensor[@name='{name}']/pose").text = " ".join(map(str, (*mount.position_m, *mount.rpy_rad)))
    joint = ET.SubElement(model, "joint", name="spin", type="revolute")
    ET.SubElement(joint, "parent").text = "world"
    ET.SubElement(joint, "child").text = "chassis"
    ET.SubElement(ET.SubElement(joint, "axis"), "xyz").text = "0 0 1"
    motor = ET.SubElement(
        model, "plugin", filename="gz-sim-joint-controller-system", name="gz::sim::systems::JointController"
    )
    ET.SubElement(motor, "joint_name").text = "spin"
    ET.SubElement(motor, "initial_velocity").text = "2"
    scene.write(path)


@contextmanager
def _launch(*command):
    # Both gz and ros2 start children. Stop the entire process group, even on failure.
    with subprocess.Popen(command, start_new_session=True) as process:
        try:
            yield
        finally:
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGTERM)
                try:
                    process.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)


async def _check_samples(config):
    sensor = create_imu_sensor(config)
    compensator = ImuCompensator(config.mount)
    rotation = config.mount.rotation_to_chassis()
    measured, corrected, rates, fields = [], [], [], []
    await sensor.start()
    try:
        async with asyncio.timeout(15):
            async for event in sensor.events():
                if isinstance(event, GyroscopeSample):
                    rate = compensator.update_gyro(event)
                    if rate is not None:
                        rates.append(rate)
                elif isinstance(event, AccelerometerSample):
                    origin = compensator.acceleration_at_origin(event)
                    if origin is not None:
                        measured.append(rotation @ event.acceleration_m_s2)
                        corrected.append(origin)
                elif isinstance(event, MagnetometerSample):
                    fields.append(compensator.magnetic_field(event))
                if min(len(corrected), len(rates)) >= 120 and len(fields) >= 160:
                    break
    except TimeoutError:
        pytest.fail(
            f"Insufficient IMU samples: gyro={len(rates)}, acceleration={len(corrected)}, magnetic={len(fields)}"
        )
    finally:
        await sensor.stop()
    acceleration = np.mean(measured[-100:], axis=0)
    chassis = np.mean(corrected[-100:], axis=0)
    gyro = np.mean(rates[-100:], axis=0)
    field = np.mean(np.linalg.norm(fields[-160:], axis=1))
    print(f"IMU m/s² {acceleration}, chassis m/s² {chassis}, gyro rad/s {gyro}, magnetic field {field:.2f} µT")
    np.testing.assert_allclose(gyro, [0, 0, 2], atol=0.01)
    # At 2 rad/s the sensor sees -ω²r = -0.2 m/s². The origin stays on the spin axis.
    np.testing.assert_allclose(acceleration, [-0.2, 0, 9.8], atol=0.04)
    np.testing.assert_allclose(chassis, [0, 0, 9.8], atol=0.04)
    assert 20 < field < 80
    # The vertical component must remain constant for a full turn (50 Hz, 2 rad/s).
    assert np.std(np.asarray(fields[-160:])[:, 2]) < 1.5


@pytest.mark.skipif(os.getenv("RUN_GAZEBO_IMU") != "1", reason="set RUN_GAZEBO_IMU=1 to run Gazebo")
def test_spinning_payload_with_tilted_offset_imu(tmp_path, monkeypatch):
    monkeypatch.setenv("GZ_PARTITION", f"payload-imu-{uuid4().hex}")
    monkeypatch.setenv("GZ_IP", "127.0.0.1")
    raw = json.loads((SIMULATION / "config/payload_manual_trilateration_config.json").read_text())["imu"]
    raw["mount"] = {"position_m": [0.05, 0, 0.079], "rpy_rad": [0.3, -0.2, 0.6]}
    config = parse_imu_configuration(raw)
    path = tmp_path / "payload.sdf"
    _write_world(path, config.mount)
    with _launch("gz", "sim", "-s", "-r", path), _launch("bash", ROOT / "docker/launchers/avion-payload-imu-bridge"):
        asyncio.run(_check_samples(config))
