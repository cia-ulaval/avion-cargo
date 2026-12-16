"""Opt-in real Gazebo/ArduPlane tests; no simulator or UART shared with the UI."""

import asyncio
import json
import math
import os
import shutil
import signal
import socket
import subprocess
import sys
import time
from dataclasses import replace
from pathlib import Path
from xml.etree import ElementTree as ET

import pytest
from pymavlink import mavutil, mavwp
from pymavlink.rotmat import Matrix3, Vector3

from shared.contracts.messages import CommandReceipt, ParkingCompleted
from simulation.gazebo_dlz import DlzCenter
from vtol.application.mission.context import MissionContext, PayloadObservation
from vtol.application.mission.decisions import MissionProgressStatus
from vtol.application.mission.interpretation import MissionInterpreter
from vtol.application.mission.services import MissionServices
from vtol.composition import build_mission_orchestrator
from vtol.domain.mission.intervention import Phase, TransferStatus
from vtol.domain.models import Pose3D
from vtol.domain.tracking import TargetMeasurement
from vtol.infrastructure.communication.mavlink.drone_mavlink_serial_connector import DroneMavlinkSerialConnector
from vtol.infrastructure.communication.mavlink.mavlink_connection_params import MavlinkConnectionParams
from vtol.infrastructure.persistence.intervention_repository import SQLiteInterventionRepository
from vtol.infrastructure.persistence.vtol_application_configuration import VtolApplicationConfiguration

pytestmark = pytest.mark.skipif(os.environ.get("GAZEBO_SITL_TESTS") != "1", reason="Opt-in Gazebo/ArduPlane test")
ROOT = Path(__file__).resolve().parents[3]
WORLD = ROOT / "simulation/worlds/paradise_vtol_payload_faruco.sdf"


class Simulation:
    def __init__(self, directory, *, render_camera=False):
        from gz.msgs10.altimeter_pb2 import Altimeter
        from gz.msgs10.fluid_pressure_pb2 import FluidPressure
        from gz.msgs10.model_pb2 import Model
        from gz.msgs10.navsat_pb2 import NavSat
        from gz.msgs10.pose_v_pb2 import Pose_V
        from gz.transport13 import Node, NodeOptions

        self.directory = directory
        self.render_camera = render_camera
        self.ap = Path(os.environ.get("ARDUPILOT_SITL_ROOT", "/home/dev/ardupilot"))
        self.plugin = Path(os.environ.get("ARDUPILOT_GAZEBO_ROOT", str(self.ap.parent / "ardupilot_gazebo")))
        self.instance = int(os.environ.get("GAZEBO_SITL_INSTANCE", "43"))
        self.port = 5760 + 10 * self.instance
        self.fdm_port = 9002 + 10 * self.instance
        self.processes, self.streams, self.messages, self.trace = [], [], [], []
        self.latest, self.pose, self.joints, self.sensors = {}, {}, {}, {}
        self.events = []
        self.home = subprocess.check_output(
            [sys.executable, str(ROOT / "simulation/world_home.py"), str(WORLD), "vtol"], text=True
        ).strip()
        self.connection = None
        self.last_rc = self.last_heartbeat = self.last_sample = 0
        self.pose_at = 0
        self.phase = "initializing"
        self.companion_tick = None
        self.rc = [1500, 1500, 1000, 1500, 1800, 1000, 1000, 1800]
        with socket.socket() as probe:
            assert probe.connect_ex(("127.0.0.1", self.port)) != 0, "Test SITL port already in use"
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
            probe.bind(("127.0.0.1", self.fdm_port))
        models = directory / "models"
        models.mkdir()
        for name in ("vtol", "payload"):
            destination = models / name
            destination.mkdir()
            source = ROOT / "simulation/models" / name
            shutil.copy(source / "model.config", destination)
            if (source / "meshes").exists():
                (destination / "meshes").symlink_to(source / "meshes", target_is_directory=True)
            tree = ET.parse(source / "model.sdf")
            model = tree.getroot().find("model")
            for link in model.findall("link"):
                for sensor in link.findall("sensor[@type='camera']"):
                    if render_camera and name == "vtol":
                        # Preserve the calibrated frame while limiting CPU rendering.
                        sensor.find("update_rate").text = "12"
                    else:
                        link.remove(sensor)
            for plugin in list(model.findall("plugin")):
                if plugin.get("name") == "d3k_sim::D3kNodeSystem":
                    # UART transport does not affect physics; do not replace live PTY paths.
                    model.remove(plugin)
                elif plugin.get("name") == "ArduPilotPlugin":
                    plugin.find("fdm_port_in").text = str(self.fdm_port)
            tree.write(destination / "model.sdf", encoding="utf-8", xml_declaration=True)
        partition = f"avion-takeoff-tests-{os.getpid()}"
        options = NodeOptions()
        options.partition = partition
        self.node = Node(options)
        assert self.node.subscribe(Pose_V, "/world/iris_runway/dynamic_pose/info", self.on_pose)
        assert self.node.subscribe(Model, "/world/iris_runway/model/vtol/joint_state", self.on_joints)
        for sensor, message in (("gnss", NavSat), ("air_pressure", FluidPressure), ("altimeter", Altimeter)):
            assert self.node.subscribe(
                message, f"/model/vtol/{sensor}", lambda reading, name=sensor: self.sensors.__setitem__(name, reading)
            )
        self.env = os.environ.copy()
        # Even without a camera, Gazebo initializes Ogre for the sensor system.
        # Apply the same EGL selection to direct pytest runs and benchmark flights.
        if "LIBGL_ALWAYS_SOFTWARE" not in self.env:
            nvidia_egl = "/usr/share/glvnd/egl_vendor.d/10_nvidia.json"
            if Path("/dev/nvidia0").is_char_device() and os.access(nvidia_egl, os.R_OK):
                self.env["LIBGL_ALWAYS_SOFTWARE"] = "0"
                self.env.setdefault("__EGL_VENDOR_LIBRARY_FILENAMES", nvidia_egl)
            else:
                self.env["LIBGL_ALWAYS_SOFTWARE"] = "1"
        self.env.update(
            GZ_PARTITION=partition,
            LP_NUM_THREADS="2",
            GZ_SIM_RESOURCE_PATH=":".join(
                map(str, (models, ROOT / "simulation/models", ROOT / "simulation/worlds", self.plugin / "models"))
            ),
            GZ_SIM_SYSTEM_PLUGIN_PATH=str(self.plugin / "build"),
        )

    def on_pose(self, message):
        for pose in message.pose:
            if pose.name != "vtol":
                continue
            q = pose.orientation
            roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x**2 + q.y**2))
            pitch = math.asin(max(-1, min(1, 2 * (q.w * q.y - q.z * q.x))))
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
            stamp = message.header.stamp
            self.pose = dict(
                x=pose.position.x,
                y=pose.position.y,
                z=pose.position.z,
                roll=roll,
                pitch=pitch,
                yaw=yaw,
                sim_time_s=stamp.sec + stamp.nsec / 1e9,
            )
            self.pose_at = time.monotonic()

    def on_joints(self, message):
        self.joints = {
            joint.name: dict(position=joint.axis1.position, velocity=joint.axis1.velocity) for joint in message.joint
        }

    def launch(self, command, name):
        stream = (self.directory / f"{name}.log").open("w")
        self.streams.append(stream)
        self.processes.append(
            subprocess.Popen(
                command,
                cwd=self.directory,
                env=self.env,
                stdout=stream,
                stderr=subprocess.STDOUT,
                start_new_session=True,
            )
        )

    def start(self, extra_parameters=""):
        scripts = self.directory / "scripts"
        scripts.mkdir()
        for name in ("plane_precland", "qland_yaw_alignment"):
            (scripts / f"{name}.lua").symlink_to(self.ap / f"libraries/AP_Scripting/applets/{name}.lua")
        parameters = self.directory / "test.parm"
        parameters.write_text("LOG_DISARMED 1\nTKOFF_ALT 30\n" + extra_parameters)
        defaults = ",".join(
            map(
                str,
                (
                    self.ap / "Tools/autotest/default_params/quadplane.parm",
                    self.ap / "Tools/autotest/default_params/quadplane-tilttrivec.parm",
                    ROOT / "simulation/config/gazebo_vtol.parm",
                    parameters,
                ),
            )
        )
        rendering = ["--headless-rendering"] if self.render_camera else []
        self.launch(["gz", "sim", "-s", "-r", "-v", "2", *rendering, str(WORLD)], "gazebo")
        self.launch(
            [
                str(self.ap / "build/sitl/bin/arduplane"),
                "-w",
                f"-I{self.instance}",
                "--model",
                "JSON",
                "--speedup",
                "1",
                "--defaults",
                defaults,
                "--home",
                self.home,
            ],
            "sitl",
        )
        deadline = time.monotonic() + 15
        while self.connection is None and time.monotonic() < deadline:
            try:
                self.connection = mavutil.mavlink_connection(
                    f"tcp:127.0.0.1:{self.port}", source_system=255, source_component=190, retries=1
                )
            except OSError:
                time.sleep(0.1)
        assert self.connection is not None, "SITL did not open its MAVLink port"
        self.until(lambda: "HEARTBEAT" in self.latest, 25, "heartbeat")
        for message_id in (24, 30, 33, 36, 74, 132, 245):
            self.command(511, message_id, 50000)
        self.until(
            lambda: any("EKF3 IMU0 is using GPS" in text for text in self.messages)
            and self.pose
            and "GLOBAL_POSITION_INT" in self.latest,
            180,
            "GPS/EKF and physics ready",
        )
        assert abs(self.pose["roll"]) < math.radians(5)
        assert abs(self.pose["pitch"]) < math.radians(5)

    def pump(self):
        if self.connection is None:
            return
        now = time.monotonic()
        if now - self.last_rc >= 0.05:
            self.connection.mav.rc_channels_override_send(1, 1, *self.rc)
            self.last_rc = now
        if now - self.last_heartbeat >= 0.5:
            self.connection.mav.heartbeat_send(6, 8, 0, 0, 0, 3)
            self.last_heartbeat = now
        while (message := self.connection.recv_match(blocking=False)) is not None:
            if message.get_srcComponent() != 1:
                continue
            self.latest[message.get_type()] = message
            if message.get_type() == "STATUSTEXT":
                self.messages.append(message.text)
                if self.pose:
                    self.record_event(message.text)
        if now - self.last_sample >= 0.1:
            self.trace.append(
                dict(
                    phase=self.phase,
                    pose=dict(self.pose),
                    joints=dict(self.joints),
                    telemetry={
                        name: self.latest[name].to_dict()
                        for name in (
                            "ATTITUDE",
                            "GLOBAL_POSITION_INT",
                            "VFR_HUD",
                            "SERVO_OUTPUT_RAW",
                            "HEARTBEAT",
                            "MISSION_CURRENT",
                            "EXTENDED_SYS_STATE",
                        )
                        if name in self.latest
                    },
                )
            )
            self.last_sample = now

    def until(self, predicate, timeout, description, flight=False):
        deadline = time.monotonic() + timeout * (5 if flight and self.render_camera else 1)
        sim_deadline = self.pose["sim_time_s"] + timeout if flight and self.pose else None
        while time.monotonic() < deadline:
            assert all(process.poll() is None for process in self.processes), f"Simulator exited: {description}"
            self.pump()
            if self.companion_tick is not None:
                self.companion_tick()
            if flight:
                assert time.monotonic() - self.pose_at < 5, "Gazebo ground-truth pose stopped updating"
                assert abs(self.pose["roll"]) < math.radians(60), f"Overturned: {self.pose}"
                assert abs(self.pose["pitch"]) < math.radians(60), f"Overturned: {self.pose}"
            if predicate():
                return
            if sim_deadline is not None and self.pose["sim_time_s"] >= sim_deadline:
                break
            time.sleep(0.01)
        raise AssertionError(f"Timeout {description}: {self.pose}; messages={self.messages[-12:]}")

    def command(self, command_id, *values):
        self.connection.mav.command_long_send(1, 1, command_id, 0, *(list(values) + [0] * (7 - len(values))))

    def record_event(self, name):
        self.events.append(dict(name=name, sim_time_s=self.pose["sim_time_s"]))

    def load_mission(self, path):
        mission = mavwp.MAVWPLoader()
        mission.load(str(path))
        self.latest.pop("MISSION_ACK", None)
        self.connection.mav.mission_count_send(1, 1, mission.count())

        def uploaded():
            request = self.latest.pop("MISSION_REQUEST_INT", None) or self.latest.pop("MISSION_REQUEST", None)
            if request is not None:
                item = mission.wp(request.seq)
                # ArduPlane also accepts INT items after a legacy request.
                # Preserve centimetre coordinates across mission uploads.
                self.connection.mav.mission_item_int_send(
                    1,
                    1,
                    item.seq,
                    item.frame,
                    item.command,
                    item.current,
                    item.autocontinue,
                    item.param1,
                    item.param2,
                    item.param3,
                    item.param4,
                    round(item.x * 1e7),
                    round(item.y * 1e7),
                    item.z,
                )
            ack = self.latest.get("MISSION_ACK")
            if ack is not None:
                assert ack.type == mavutil.mavlink.MAV_MISSION_ACCEPTED
                return True
            return False

        self.until(uploaded, 30, "mission upload")
        return mission

    def mode(self, name):
        mode_id = self.connection.mode_mapping()[name]
        self.connection.mav.set_mode_send(1, 1, mode_id)
        self.until(lambda: self.latest["HEARTBEAT"].custom_mode == mode_id, 8, f"mode {name}")

    def hold(self, seconds):
        start = self.latest["GLOBAL_POSITION_INT"].time_boot_ms
        self.until(
            lambda: self.latest["GLOBAL_POSITION_INT"].time_boot_ms - start >= seconds * 1000,
            seconds * 8 + 20,
            "flight observation",
            flight=True,
        )

    def close(self):
        (self.directory / "trace.json").write_text(
            json.dumps(dict(trace=self.trace, messages=self.messages, events=self.events))
        )
        if self.connection:
            self.connection.close()
        for process in reversed(self.processes):
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGTERM)
                try:
                    process.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait(timeout=5)
        for stream in self.streams:
            stream.close()
        self.node.unsubscribe("/world/iris_runway/dynamic_pose/info")
        self.node.unsubscribe("/world/iris_runway/model/vtol/joint_state")
        for sensor in ("gnss", "air_pressure", "altimeter"):
            self.node.unsubscribe(f"/model/vtol/{sensor}")


def test_paradise_geolocation_and_instruments(tmp_path):
    simulation = Simulation(tmp_path)
    try:
        simulation.start()
        simulation.until(
            lambda: {"VFR_HUD", "GPS_RAW_INT"} <= simulation.latest.keys() and len(simulation.sensors) == 3,
            30,
            "GNSS, pressure, altimeter and airspeed data",
        )
        latitude, longitude, elevation, heading = map(float, simulation.home.split(","))
        gps = simulation.latest["GPS_RAW_INT"]
        reference = simulation.sensors["gnss"]
        assert gps.fix_type >= 3
        assert gps.lat / 1e7 == pytest.approx(latitude, abs=0.00003)
        assert gps.lon / 1e7 == pytest.approx(longitude, abs=0.00003)
        assert gps.alt / 1000 == pytest.approx(elevation, abs=3)
        assert reference.latitude_deg == pytest.approx(latitude, abs=0.00001)
        assert reference.longitude_deg == pytest.approx(longitude, abs=0.00001)
        assert reference.altitude == pytest.approx(elevation, abs=0.5)
        assert simulation.sensors["air_pressure"].pressure == pytest.approx(101325, abs=100)
        assert abs(simulation.sensors["altimeter"].vertical_position) < 0.5
        flight = simulation.latest["VFR_HUD"]
        assert flight.heading == pytest.approx(heading, abs=6)
        assert flight.groundspeed < 0.5
        assert flight.airspeed == pytest.approx(3.3, abs=0.75)
    finally:
        simulation.close()


@pytest.mark.parametrize("scenario", ["vtol", "fixed-wing"])
def test_gazebo_takeoff_without_overturning(tmp_path, scenario):
    simulation = Simulation(tmp_path)
    try:
        simulation.start()
        simulation.mode("QHOVER" if scenario == "vtol" else "FBWA")
        simulation.command(400, 1)
        simulation.until(lambda: simulation.latest["HEARTBEAT"].base_mode & 128, 10, "normal arming")
        simulation.phase = "takeoff"
        if scenario == "vtol":
            simulation.rc[2] = 1700
        else:
            simulation.mode("TAKEOFF")
        simulation.until(lambda: simulation.pose["z"] > 10, 120, "takeoff above 10 m", flight=True)
        simulation.phase = "airborne"
        if scenario == "vtol":
            simulation.rc[2] = 1500
            simulation.until(
                lambda: (distance := simulation.latest.get("DISTANCE_SENSOR")) is not None
                and distance.orientation == 25
                and abs(distance.current_distance / 100 - simulation.pose["z"]) < 1.5,
                15,
                "downward rangefinder reading above the runway",
                flight=True,
            )
        simulation.hold(8 if scenario == "vtol" else 30)
        airborne = [row["pose"]["z"] for row in simulation.trace if row["phase"] == "airborne"]
        assert min(airborne) > 5, "Aircraft returned to ground after takeoff"
        if scenario == "vtol":
            simulation.phase = "landing"
            simulation.mode("QLAND")
            simulation.until(
                lambda: simulation.pose["z"] < 0.18
                and simulation.latest.get("EXTENDED_SYS_STATE") is not None
                and simulation.latest["EXTENDED_SYS_STATE"].landed_state == 1,
                240,
                "vertical touchdown",
                flight=True,
            )
            simulation.rc[2] = 1000
            simulation.command(400, 0)
            simulation.until(lambda: not simulation.latest["HEARTBEAT"].base_mode & 128, 10, "ground disarming")
            assert abs(simulation.pose["roll"]) < math.radians(5)
            assert abs(simulation.pose["pitch"]) < math.radians(5)
    finally:
        simulation.close()
    assert "hash table bucket overflow" not in (tmp_path / "gazebo.log").read_text(errors="replace")


def assert_runway_rollout(simulation):
    rollout = [row["pose"] for row in simulation.trace if row["phase"] == "rollout"]
    assert rollout, "No ground-roll poses"
    # Pavement extends roughly from station -20 to +195, width ~15 m.
    runway_yaw = math.radians(90 - float(simulation.home.split(",")[3]))
    for pose in rollout:
        along = math.cos(runway_yaw) * pose["x"] + math.sin(runway_yaw) * pose["y"]
        across = -math.sin(runway_yaw) * pose["x"] + math.cos(runway_yaw) * pose["y"]
        assert 0 < along < 190, f"Outside runway length after the practice start line: {pose}"
        assert abs(across) < 6, f"Outside runway width: {pose}"
        assert pose["z"] < 0.4, f"Bounced after touchdown: {pose}"
        yaw_error = math.atan2(math.sin(pose["yaw"] - runway_yaw), math.cos(pose["yaw"] - runway_yaw))
        assert abs(yaw_error) < math.radians(20), f"Lost runway heading during rollout: {pose}"


def test_gazebo_fixed_wing_runway_landing(tmp_path):
    simulation = Simulation(tmp_path)
    try:
        simulation.start((ROOT / "simulation/config/gazebo_fixed_wing_landing.parm").read_text())
        mission = simulation.load_mission(ROOT / "simulation/missions/paradise_fixed_wing.waypoints")
        landing_seq = mission.count() - 1
        assert mission.wp(landing_seq).command == mavutil.mavlink.MAV_CMD_NAV_LAND
        simulation.mode("FBWA")
        simulation.command(400, 1)
        simulation.until(lambda: simulation.latest["HEARTBEAT"].base_mode & 128, 10, "normal arming")
        simulation.phase = "circuit"
        simulation.mode("AUTO")
        simulation.connection.mav.mission_set_current_send(1, 1, 1)
        simulation.until(lambda: simulation.pose["z"] > 10, 90, "conventional lift-off", flight=True)
        simulation.until(
            lambda: simulation.latest.get("MISSION_CURRENT") is not None
            and simulation.latest["MISSION_CURRENT"].seq == landing_seq,
            900,
            "complete circuit to NAV_LAND",
            flight=True,
        )
        simulation.phase = "landing"
        assert simulation.pose["z"] < 30, "Landing started too high for the planned 20 m final approach"
        simulation.until(lambda: simulation.pose["z"] < 0.18, 180, "runway touchdown", flight=True)
        simulation.phase = "rollout"
        simulation.until(
            lambda: not simulation.latest["HEARTBEAT"].base_mode & 128
            and simulation.latest["VFR_HUD"].groundspeed < 0.1,
            600,
            "rollout and automatic disarming",
            flight=True,
        )
        simulation.hold(3)
        landing = [row for row in simulation.trace if row["phase"] in ("landing", "rollout")]
        assert landing
        flare_heights = [
            float(text.split()[1].removesuffix("m")) for text in simulation.messages if text.startswith("Flare ")
        ]
        assert flare_heights and max(flare_heights) < 10, "Flare started before reaching a safe touchdown height"
        for row in landing:
            telemetry = row["telemetry"]
            assert telemetry["HEARTBEAT"]["custom_mode"] == 10, "Left AUTO during fixed-wing landing"
            assert telemetry["EXTENDED_SYS_STATE"]["vtol_state"] == 4, "VTOL assistance during landing"
            assert telemetry["SERVO_OUTPUT_RAW"]["servo8_raw"] == 1000, "Rear lift motor running"
        assert_runway_rollout(simulation)
        assert abs(simulation.pose["roll"]) < math.radians(5)
        assert abs(simulation.pose["pitch"]) < math.radians(5)
    finally:
        simulation.close()
    assert "hash table bucket overflow" not in (tmp_path / "gazebo.log").read_text(errors="replace")


@pytest.mark.parametrize("confirm_deposit", [True, False], ids=["confirmed", "timeout"])
def test_gazebo_advanced_lands_at_dlz_and_returns_to_runway(tmp_path, confirm_deposit):
    render_camera = os.environ.get("GAZEBO_ADVANCED_CAMERA") == "1"
    simulation = Simulation(tmp_path, render_camera=render_camera)
    runner = asyncio.Runner()
    drone = DroneMavlinkSerialConnector(
        MavlinkConnectionParams(f"tcp:127.0.0.1:{simulation.port + 2}", timeout=10, read_mission_plan=True)
    )
    orchestrator = None
    try:
        configs = ROOT / "simulation/config"
        parameters = "\n".join(
            (configs / name).read_text() for name in ("gazebo_fixed_wing_landing.parm", "gazebo_advanced.parm")
        )
        if profile := os.environ.get("GAZEBO_ADVANCED_PARAMETERS"):
            parameters += "\n" + Path(profile).read_text()
        simulation.start(parameters + "\nSERIAL1_PROTOCOL 2\n")
        reference_path = ROOT / "simulation/missions/paradise_advanced.waypoints"
        mission_path = Path(os.environ.get("GAZEBO_ADVANCED_MISSION", reference_path)).resolve()
        mission = simulation.load_mission(mission_path)
        dlz_landing = next(
            item.seq for item in mission.wpoints if item.command == mavutil.mavlink.MAV_CMD_NAV_LOITER_UNLIM
        )
        dlz_takeoff = next(
            item.seq for item in mission.wpoints if item.command == mavutil.mavlink.MAV_CMD_NAV_VTOL_TAKEOFF
        )
        application = VtolApplicationConfiguration.from_file(configs / "main_vtol_config.json")
        config = application.mission
        payload_config = json.loads((configs / "main_payload_config.json").read_text())
        confirmation_delay = payload_config["simulated_undock_confirmation_s"]
        world = ET.parse(WORLD).getroot().find("world")
        dlz = DlzCenter.from_world(world)
        marker_length = application.autolanding.targeted_marker.length

        class LandingTarget:
            async def start(self):
                pass

            async def step(self, status, *, allowed):
                relative = Vector3(*dlz.relative_ned(simulation.pose))
                if not 0.4 < relative.z < 15:
                    return
                attitude = simulation.latest["ATTITUDE"]
                rotation = Matrix3()
                rotation.from_euler(attitude.roll, attitude.pitch, attitude.yaw)
                target = rotation.transposed() * relative
                if target.z > 0 and allowed():
                    position = Pose3D(target.x, target.y, target.z)
                    drone.send_landing_target(position, (marker_length, marker_length))
                    return TargetMeasurement(position, last_tick)
                return None

            async def stop(self):
                pass

        class PayloadLink:
            payload_id = config.dlz_delivery.payload_id
            completion = None
            pending = None

            async def request_undock(self, target, *, command_id):
                if not confirm_deposit:
                    # A dead link must not suspend the flight controller's 45 s deadline.
                    await asyncio.Future()
                receipt = CommandReceipt(command_id, accepted=True)
                self.pending = ParkingCompleted(receipt.command_id, target)
                self.requested_at_s = simulation.pose["sim_time_s"]
                simulation.record_event("Payload deposit requested")
                return receipt

            def observe_completion(self, now):
                if self.pending is None:
                    return (self.completion,) if self.completion else ()
                if simulation.pose["sim_time_s"] >= self.requested_at_s + confirmation_delay:
                    self.completion = PayloadObservation(config.dlz_delivery.payload_id, self.pending, now)
                    self.pending = None
                    simulation.record_event("Payload deposit acknowledged")
                return (self.completion,) if self.completion else ()

        payload = PayloadLink()

        def observe():
            status = drone.get_status()
            now = time.monotonic()
            return MissionContext(
                drone_status=status,
                mission_execution_status=drone.get_mission_execution_status(),
                payload_observations=payload.observe_completion(now),
                captured_monotonic_s=now,
            )

        landing = LandingTarget()
        if render_camera:
            from vtol.application.autolanding.mission_landing import MissionPrecisionLanding
            from vtol.composition import build_landing_service

            autolanding = application.autolanding
            topic = autolanding.camera_config.simulation_topic_name
            bridge = tmp_path / "camera-bridge.json"
            bridge_mapping = dict(
                ros_topic_name=topic,
                gz_topic_name=topic,
                ros_type_name="sensor_msgs/msg/Image",
                gz_type_name="gz.msgs.Image",
                direction="GZ_TO_ROS",
                lazy=True,
            )
            bridge.write_text(json.dumps([bridge_mapping]))
            simulation.launch(
                ["ros2", "run", "ros_gz_bridge", "parameter_bridge", "--ros-args", "-p", f"config_file:={bridge}"],
                "camera-bridge",
            )
            streaming = replace(autolanding.streaming_config, port=18800 + simulation.instance)
            autolanding = replace(autolanding, streaming_config=streaming)
            landing = MissionPrecisionLanding(
                lambda: build_landing_service(autolanding, use_simulated_cam=True, drone=drone)
            )
        drone.connect()
        if render_camera:
            # Headless software rendering can advance SITL below real time.
            drone.status.heartbeat_timeout_s = 8.0
        journal = SQLiteInterventionRepository(tmp_path / "interventions.sqlite3")
        orchestrator = build_mission_orchestrator(
            observe,
            MissionServices(landing, drone, config, payload),
            repository=journal,
            vision_period_s=1 / max(1, application.autolanding.camera_config.fps) if render_camera else None,
        )
        last_tick = 0.0
        touchdown = None

        def tick():
            nonlocal last_tick, touchdown
            now = time.monotonic()
            if now - last_tick >= 0.05:
                last_tick = now
                progress = runner.run(orchestrator.step())
                assert progress.status is not MissionProgressStatus.FAILED, progress.description
                if touchdown is None and orchestrator.current_state_name == "payload_transfer":
                    touchdown = now

        simulation.companion_tick = tick

        simulation.mode("FBWA")
        simulation.command(mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1)
        simulation.until(lambda: simulation.latest["HEARTBEAT"].base_mode & 128, 10, "initial arming")
        simulation.phase = "outbound"
        simulation.mode("AUTO")
        simulation.connection.mav.mission_set_current_send(1, 1, 1)
        simulation.until(
            lambda: (
                simulation.latest.get("MISSION_CURRENT") is not None
                and simulation.latest["MISSION_CURRENT"].seq == dlz_landing
            ),
            240,
            "arrival at the VTOL landing item",
            flight=True,
        )
        downloaded = drone.get_mission_execution_status().plan
        assert downloaded is not None, "companion did not receive the active flight plan"
        delivery = config.dlz_delivery
        interpreter = MissionInterpreter(delivery.latitude_deg, delivery.longitude_deg, delivery.plan_tolerance_m)
        route = interpreter.resolve(downloaded)
        assert route is not None and (route.hold, route.departure) == (dlz_landing, dlz_takeoff)
        arc_items = set(range(3, dlz_landing - 2))
        arc_entry = mission.wp(2)
        latitude, longitude, _, _ = map(float, simulation.home.split(","))
        entry_east = math.radians(arc_entry.y - longitude) * 6371000 * math.cos(math.radians(latitude))
        entry_north = math.radians(arc_entry.x - latitude) * 6371000
        heading = math.atan2(entry_north, entry_east)
        radius = 114
        center_east = entry_east - radius * math.sin(heading)
        center_north = entry_north + radius * math.cos(heading)
        arc_samples = [
            row
            for row in simulation.trace
            if row["telemetry"].get("MISSION_CURRENT", {}).get("seq") in arc_items and row["pose"]
        ]
        arc = [(row["pose"]["x"] - center_east, row["pose"]["y"] - center_north) for row in arc_samples]
        assert arc_samples
        if mission_path == reference_path:
            assert {row["telemetry"]["MISSION_CURRENT"]["seq"] for row in arc_samples} == arc_items
            radial_error = max(abs(math.hypot(*point) - radius) for point in arc)
            assert radial_error < 20, f"Aircraft departed the arc by {radial_error:.1f} m"
            sweep = sum(
                math.remainder(math.atan2(b[1], b[0]) - math.atan2(a[1], a[0]), math.tau) for a, b in zip(arc, arc[1:])
            )
            assert 215 < math.degrees(sweep) < 265, f"Unexpected arc sweep: {math.degrees(sweep):.1f}°"
        # Check the speed and bank envelope from gazebo_vtol.parm.
        airspeeds = [row["telemetry"]["VFR_HUD"]["airspeed"] for row in arc_samples]
        assert min(airspeeds) > 11 and max(airspeeds) < 25
        assert max(abs(row["pose"]["roll"]) for row in arc_samples) < math.radians(45)
        simulation.phase = "dlz_landing"
        # The companion owns the neutral throttle during its precision loiter.
        simulation.rc[2] = 65535
        simulation.rc[6] = 65535
        simulation.until(
            lambda: not simulation.latest["HEARTBEAT"].base_mode & 128 and simulation.pose["z"] < 0.3,
            150,
            "disarmed at the DLZ",
            flight=True,
        )
        assert simulation.latest["HEARTBEAT"].custom_mode == simulation.connection.mode_mapping()["QLAND"]
        assert any("PLND: PrecLoiter enabled" in message for message in simulation.messages)
        assert any("PLND: Target Acquired" in message for message in simulation.messages)
        qloiter = simulation.connection.mode_mapping()["QLOITER"]
        qland = simulation.connection.mode_mapping()["QLAND"]
        initial_descent = next(
            i
            for i, row in enumerate(simulation.trace)
            if row["telemetry"].get("HEARTBEAT", {}).get("custom_mode") == qland
        )
        hover_altitudes = [
            row["pose"]["z"]
            for row in simulation.trace[:initial_descent]
            if row["phase"] == "dlz_landing" and row["telemetry"]["HEARTBEAT"]["custom_mode"] == qloiter
        ]
        hover_height = mission.wp(dlz_landing).z
        assert hover_altitudes and all(abs(height - hover_height) < 1.2 for height in hover_altitudes)
        assert math.hypot(simulation.pose["x"] - dlz.east, simulation.pose["y"] - dlz.north) < 1.0
        assert touchdown is not None
        simulation.phase = "payload_stop"
        simulation.until(
            lambda: simulation.latest["HEARTBEAT"].custom_mode == simulation.connection.mode_mapping()["AUTO"]
            and simulation.latest["HEARTBEAT"].base_mode & 128
            and simulation.latest["MISSION_CURRENT"].seq == dlz_takeoff,
            config.dlz_delivery.ground_timeout_s + 15,
            "companion restarts VTOL takeoff after the deposit decision",
            flight=True,
        )
        if confirm_deposit:
            assert payload.completion is not None
            assert (
                payload.completion.received_monotonic_s
                <= time.monotonic()
                < touchdown + config.dlz_delivery.ground_timeout_s
            )
        else:
            assert (
                config.dlz_delivery.ground_timeout_s
                <= time.monotonic() - touchdown
                < config.dlz_delivery.ground_timeout_s + 8
            )
        simulation.phase = "return"
        simulation.until(
            lambda: simulation.latest["MISSION_CURRENT"].seq == mission.count() - 1,
            260,
            "return to the conventional runway landing item",
            flight=True,
        )
        simulation.phase = "runway_landing"
        simulation.until(lambda: simulation.pose["z"] < 0.18, 180, "runway touchdown", flight=True)
        simulation.phase = "rollout"
        simulation.until(
            lambda: (
                not simulation.latest["HEARTBEAT"].base_mode & 128 and simulation.latest["VFR_HUD"].groundspeed < 0.1
            ),
            220,
            "stopped and disarmed on the runway",
            flight=True,
        )
        simulation.hold(3)
        assert simulation.pose["z"] < 0.3
        assert_runway_rollout(simulation)
        visit = journal.latest()
        assert visit is not None and visit.phase is Phase.COMPLETED and visit.command_id
        assert visit.transfer is (TransferStatus.CONFIRMED if confirm_deposit else TransferStatus.TIMED_OUT)
    finally:
        if orchestrator is not None:
            runner.run(orchestrator.close())
        runner.close()
        drone.close()
        simulation.close()


def test_gazebo_servos_follow_position_commands(tmp_path):
    from gz.msgs10.double_pb2 import Double

    simulation = Simulation(tmp_path)
    model_path = tmp_path / "models/vtol/model.sdf"
    tree = ET.parse(model_path)
    model = tree.getroot().find("model")
    model.remove(model.find("plugin[@name='ArduPilotPlugin']"))
    tree.write(model_path, encoding="utf-8", xml_declaration=True)
    try:
        simulation.launch(
            ["gz", "sim", "-s", "-r", "-v", "2", str(WORLD)],
            "gazebo",
        )
        simulation.until(lambda: len(simulation.joints) >= 13, 20, "joint-state publisher ready")
        servos = {
            "front_steering_joint": (0.35, -0.35, 0),
            "left_flap_joint": (0.35, -0.35, 0),
            "right_flap_joint": (0.35, -0.35, 0),
            "back_flap_joint": (0.35, -0.35, 0),
        }
        for joint, positions in servos.items():
            publisher = simulation.node.advertise(f"/model/vtol/joint/{joint}/0/cmd_pos", Double)
            for target in positions:

                def reached():
                    publisher.publish(Double(data=target))
                    state = simulation.joints[joint]
                    # cmd_max limits the velocity command; ground contact can
                    # still generate transient constraint impulses on a tyre.
                    return abs(state["position"] - target) < 0.01 and abs(state["velocity"]) < 0.1

                simulation.until(reached, 3, f"{joint} reaching {target} radians")
    finally:
        simulation.close()
