"""Opt-in real Gazebo/ArduPlane tests; no simulator or UART shared with the UI."""

import json
import math
import os
import shutil
import signal
import socket
import subprocess
import time
from pathlib import Path
from xml.etree import ElementTree as ET

import pytest
from pymavlink import mavutil

pytestmark = pytest.mark.skipif(os.environ.get("GAZEBO_SITL_TESTS") != "1", reason="Opt-in Gazebo/ArduPlane test")
ROOT = Path(__file__).resolve().parents[3]


class Simulation:
    def __init__(self, directory):
        from gz.msgs10.model_pb2 import Model
        from gz.msgs10.pose_v_pb2 import Pose_V
        from gz.transport13 import Node, NodeOptions

        self.directory = directory
        self.ap = Path(os.environ.get("ARDUPILOT_SITL_ROOT", "/home/dev/ardupilot"))
        self.plugin = Path(os.environ.get("ARDUPILOT_GAZEBO_ROOT", str(self.ap.parent / "ardupilot_gazebo")))
        self.instance = int(os.environ.get("GAZEBO_SITL_INSTANCE", "43"))
        self.port = 5760 + 10 * self.instance
        self.fdm_port = 9002 + 10 * self.instance
        self.processes, self.streams, self.messages, self.trace = [], [], [], []
        self.latest, self.pose, self.joints = {}, {}, {}
        self.connection = None
        self.last_rc = self.last_heartbeat = self.last_sample = 0
        self.pose_at = 0
        self.phase = "initializing"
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
        self.env = os.environ.copy()
        self.env.update(
            GZ_PARTITION=partition,
            LIBGL_ALWAYS_SOFTWARE="1",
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
            self.pose = dict(x=pose.position.x, y=pose.position.y, z=pose.position.z, roll=roll, pitch=pitch)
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

    def start(self):
        scripts = self.directory / "scripts"
        scripts.mkdir()
        for name in ("plane_precland", "qland_yaw_alignment"):
            (scripts / f"{name}.lua").symlink_to(self.ap / f"libraries/AP_Scripting/applets/{name}.lua")
        parameters = self.directory / "test.parm"
        parameters.write_text("LOG_DISARMED 1\nTKOFF_ALT 30\n")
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
        self.launch(
            ["gz", "sim", "-s", "-r", "-v", "2", str(ROOT / "simulation/worlds/paradise_vtol_payload_faruco.sdf")],
            "gazebo",
        )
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
                "-35.363262,149.165237,584,0",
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
        for message_id in (24, 30, 33, 36, 74, 245):
            self.command(511, message_id, 50000)
        self.until(
            lambda: any("EKF3 IMU0 is using GPS" in text for text in self.messages)
            and self.pose
            and "GLOBAL_POSITION_INT" in self.latest,
            90,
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
        if now - self.last_sample >= 0.1:
            self.trace.append(
                dict(
                    phase=self.phase,
                    pose=dict(self.pose),
                    joints=dict(self.joints),
                    telemetry={
                        name: self.latest[name].to_dict()
                        for name in ("ATTITUDE", "GLOBAL_POSITION_INT", "VFR_HUD", "SERVO_OUTPUT_RAW")
                        if name in self.latest
                    },
                )
            )
            self.last_sample = now

    def until(self, predicate, timeout, description, flight=False):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            assert all(process.poll() is None for process in self.processes), f"Simulator exited: {description}"
            self.pump()
            if flight:
                assert time.monotonic() - self.pose_at < 2, "Gazebo ground-truth pose stopped updating"
                assert abs(self.pose["roll"]) < math.radians(60), f"Overturned: {self.pose}"
                assert abs(self.pose["pitch"]) < math.radians(60), f"Overturned: {self.pose}"
            if predicate():
                return
            time.sleep(0.01)
        raise AssertionError(f"Timeout {description}: {self.pose}; messages={self.messages[-12:]}")

    def command(self, command_id, *values):
        self.connection.mav.command_long_send(1, 1, command_id, 0, *(list(values) + [0] * (7 - len(values))))

    def mode(self, name):
        mode_id = self.connection.mode_mapping()[name]
        self.connection.mav.set_mode_send(1, 1, mode_id)
        self.until(lambda: self.latest["HEARTBEAT"].custom_mode == mode_id, 8, f"mode {name}")

    def hold(self, seconds):
        start = self.latest["GLOBAL_POSITION_INT"].time_boot_ms
        self.until(
            lambda: self.latest["GLOBAL_POSITION_INT"].time_boot_ms - start >= seconds * 1000,
            seconds * 4 + 10,
            "flight observation",
            flight=True,
        )

    def close(self):
        (self.directory / "trace.json").write_text(json.dumps(dict(trace=self.trace, messages=self.messages)))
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
                120,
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
            ["gz", "sim", "-s", "-r", "-v", "2", str(ROOT / "simulation/worlds/paradise_vtol_payload_faruco.sdf")],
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
