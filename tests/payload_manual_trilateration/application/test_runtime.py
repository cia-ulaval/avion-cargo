import asyncio
from types import SimpleNamespace

import pytest

from payload.application.imu.calibration_service import ImuCalibrationService
from payload.domain.body_velocity import BodyVelocity
from payload.domain.imu.calibration import ImuCalibrationRequest, ImuCalibrationResult
from payload_manual_trilateration.application.runtime import ManualControlLimits, ManualControlRuntime
from payload_manual_trilateration.domain.manual_control import ManualControlCommand, ReferenceVelocity


class FakePeer:
    def __init__(self):
        self.queue = asyncio.Queue()
        self.calibration_queue = asyncio.Queue()
        self.calibration_statuses = []

    async def start(self):
        pass

    async def send_status(self, session_id, sequence, armed, session_active):
        self.status_messages = getattr(self, "status_messages", [])
        self.status_messages.append((session_id, sequence, armed, session_active))

    async def events(self):
        while True:
            yield await self.queue.get()

    async def calibration_requests(self):
        while True:
            request = await self.calibration_queue.get()
            if request is None:
                return
            yield request

    async def send_imu_calibration_status(self, request_id, state, *, message=None, result=None):
        self.calibration_statuses.append((request_id, state, message, result))


class FakeWheelController:
    def __init__(self):
        self.commands = []
        self.stops = 0
        self.fail_next_command = False
        self.fail_next_stop = False

    async def stop(self):
        self.stops += 1
        if self.fail_next_stop:
            self.fail_next_stop = False
            raise RuntimeError("simulated wheel stop failure")

    async def set_body_velocity(self, velocity):
        if self.fail_next_command:
            self.fail_next_command = False
            raise RuntimeError("simulated wheel command failure")
        self.commands.append(velocity)


class FakePositioning:
    def __init__(self):
        self.velocities = []
        self.snapshot = SimpleNamespace(heading=SimpleNamespace(angle_rad=0.0))

    def latest_state(self):
        return None

    def set_body_velocity(self, velocity):
        self.velocities.append(velocity)


class FakeDistanceSensor:
    def __init__(self):
        self.started = False
        self.stopped = False

    async def start_ranging(self):
        self.started = True

    async def stop_ranging(self):
        self.stopped = True

    async def events(self):
        while True:
            await asyncio.sleep(1)
            yield None


class FakeImuSensor:
    async def start(self):
        pass

    async def stop(self):
        pass

    async def events(self):
        while True:
            await asyncio.sleep(1)
            yield None


class FakeCalibrator:
    def __init__(self, *, blocked=False):
        self.started = asyncio.Event()
        self.release = asyncio.Event()
        self.blocked = blocked
        self.calls = 0

    async def calibrate_and_save(self, duration_seconds):
        self.calls += 1
        self.started.set()
        if self.blocked:
            await self.release.wait()
        return ImuCalibrationResult(0.01, 2, True)


async def wait_until(predicate, timeout=1.0):
    deadline = asyncio.get_running_loop().time() + timeout
    while not predicate():
        if asyncio.get_running_loop().time() >= deadline:
            raise TimeoutError("condition was not reached")
        await asyncio.sleep(0.005)


@pytest.mark.asyncio
async def test_manual_runtime_requires_arm_and_applies_drive_command():
    peer = FakePeer()
    wheels = FakeWheelController()
    sensor = FakeDistanceSensor()
    runtime = ManualControlRuntime(peer, wheels, sensor, ManualControlLimits(command_timeout_ms=500))
    stop_event = asyncio.Event()
    task = asyncio.create_task(runtime.run(stop_event))
    try:
        await peer.queue.put(ManualControlCommand("session-a", 1, "drive", ReferenceVelocity(0.1, 0.0, 0.0)))
        await asyncio.sleep(0.04)
        assert wheels.commands == []

        await peer.queue.put(ManualControlCommand("session-a", 2, "arm"))
        await peer.queue.put(ManualControlCommand("session-a", 3, "drive", ReferenceVelocity(0.3, 0.0, 2.0)))
        await asyncio.sleep(0.06)
        assert wheels.commands == [BodyVelocity(0.3, 0.0, 2.0)]
        assert sensor.started
    finally:
        stop_event.set()
        await task
    assert sensor.stopped
    assert wheels.stops >= 2


@pytest.mark.asyncio
async def test_heartbeat_renews_lease_without_reapplying_unchanged_setpoint():
    peer = FakePeer()
    wheels = FakeWheelController()
    sensor = FakeDistanceSensor()
    runtime = ManualControlRuntime(peer, wheels, sensor, ManualControlLimits(command_timeout_ms=500))
    stop_event = asyncio.Event()
    task = asyncio.create_task(runtime.run(stop_event))
    velocity = ReferenceVelocity(0.1, 0.0, 0.0)
    try:
        await peer.queue.put(ManualControlCommand("session-a", 1, "arm"))
        await peer.queue.put(ManualControlCommand("session-a", 2, "drive", velocity))
        await peer.queue.put(ManualControlCommand("session-a", 3, "drive", velocity))
        await peer.queue.put(ManualControlCommand("session-a", 4, "drive", ReferenceVelocity(0.2, 0.0, 0.0)))
        await asyncio.sleep(0.04)
        assert wheels.commands == [BodyVelocity(0.1, 0.0, 0.0), BodyVelocity(0.2, 0.0, 0.0)]
    finally:
        stop_event.set()
        await task


@pytest.mark.asyncio
async def test_manual_runtime_watchdog_stops_and_disarms():
    peer = FakePeer()
    wheels = FakeWheelController()
    sensor = FakeDistanceSensor()
    runtime = ManualControlRuntime(peer, wheels, sensor, ManualControlLimits(command_timeout_ms=100))
    stop_event = asyncio.Event()
    task = asyncio.create_task(runtime.run(stop_event))
    try:
        await peer.queue.put(ManualControlCommand("session-a", 1, "arm"))
        await peer.queue.put(ManualControlCommand("session-a", 2, "drive", ReferenceVelocity(0.05, 0.0, 0.0)))
        await asyncio.sleep(0.2)
        stops_after_watchdog = wheels.stops
        commands_after_watchdog = len(wheels.commands)
        await asyncio.sleep(0.08)
        assert wheels.stops >= stops_after_watchdog
        assert len(wheels.commands) == commands_after_watchdog
        assert runtime._armed is False
    finally:
        stop_event.set()
        await task


@pytest.mark.asyncio
async def test_stop_and_disarm_write_zero_without_waiting_for_a_control_tick():
    peer = FakePeer()
    wheels = FakeWheelController()
    sensor = FakeDistanceSensor()
    runtime = ManualControlRuntime(peer, wheels, sensor, ManualControlLimits(command_timeout_ms=500))
    stop_event = asyncio.Event()
    task = asyncio.create_task(runtime.run(stop_event))
    try:
        await peer.queue.put(ManualControlCommand("session-a", 1, "arm"))
        await peer.queue.put(ManualControlCommand("session-a", 2, "drive", ReferenceVelocity(0.05, 0.0, 0.0)))
        await asyncio.sleep(0.02)
        stops_before_stop = wheels.stops
        await peer.queue.put(ManualControlCommand("session-a", 3, "stop"))
        await asyncio.sleep(0.02)
        assert wheels.stops > stops_before_stop
        stops_before_disarm = wheels.stops
        await peer.queue.put(ManualControlCommand("session-a", 4, "disarm"))
        await asyncio.sleep(0.02)
        assert wheels.stops > stops_before_disarm
    finally:
        stop_event.set()
        await task


@pytest.mark.asyncio
async def test_failed_safety_stop_is_retried_by_a_delayed_retry_task():
    peer = FakePeer()
    wheels = FakeWheelController()
    sensor = FakeDistanceSensor()
    positioning = FakePositioning()
    runtime = ManualControlRuntime(peer, wheels, sensor, ManualControlLimits(command_timeout_ms=500), positioning)
    stop_event = asyncio.Event()
    task = asyncio.create_task(runtime.run(stop_event))
    try:
        await peer.queue.put(ManualControlCommand("session-a", 1, "arm"))
        await peer.queue.put(ManualControlCommand("session-a", 2, "drive", ReferenceVelocity(0.05, 0.0, 0.0)))
        await asyncio.sleep(0.02)
        assert positioning.velocities[-1] == BodyVelocity(0.05, 0.0, 0.0)
        wheels.fail_next_stop = True
        await peer.queue.put(ManualControlCommand("session-a", 3, "disarm"))
        await asyncio.sleep(0.05)
        # A failed hardware stop does not make the previous setpoint disappear
        # from the fusion input. The zero command is published only on success.
        assert positioning.velocities[-1] == BodyVelocity(0.05, 0.0, 0.0)
        await asyncio.sleep(0.25)
        assert positioning.velocities[-1] == BodyVelocity(0.0, 0.0, 0.0)
        assert runtime._armed is False
        assert runtime._outputs_may_be_active is False
        assert wheels.stops >= 4  # startup, arm, failed disarm, and successful retry
    finally:
        stop_event.set()
        await task


@pytest.mark.asyncio
async def test_actuator_command_failure_disarms_without_terminating_runtime():
    peer = FakePeer()
    wheels = FakeWheelController()
    sensor = FakeDistanceSensor()
    runtime = ManualControlRuntime(peer, wheels, sensor, ManualControlLimits(command_timeout_ms=500))
    stop_event = asyncio.Event()
    task = asyncio.create_task(runtime.run(stop_event))
    try:
        await peer.queue.put(ManualControlCommand("session-a", 1, "arm"))
        await asyncio.sleep(0.03)
        wheels.fail_next_command = True
        await peer.queue.put(ManualControlCommand("session-a", 2, "drive", ReferenceVelocity(0.05, 0.0, 0.0)))
        await asyncio.sleep(0.04)

        assert not task.done()
        assert wheels.stops >= 2
        assert peer.status_messages[-1] == ("session-a", 2, False, True)
    finally:
        stop_event.set()
        await task


def test_manual_control_limits_default_to_one_second_command_lease():
    assert ManualControlLimits().command_timeout_ms == 1000


def test_manual_control_limits_reject_invalid_command_timeout():
    with pytest.raises(ValueError):
        ManualControlLimits(command_timeout_ms=20)


@pytest.mark.asyncio
async def test_new_controller_session_can_rearm_with_a_fresh_sequence():
    peer = FakePeer()
    wheels = FakeWheelController()
    sensor = FakeDistanceSensor()
    runtime = ManualControlRuntime(peer, wheels, sensor, ManualControlLimits(command_timeout_ms=500))
    stop_event = asyncio.Event()
    task = asyncio.create_task(runtime.run(stop_event))
    try:
        await peer.queue.put(ManualControlCommand("session-a", 10, "arm"))
        await peer.queue.put(ManualControlCommand("session-a", 11, "drive", ReferenceVelocity(0.05, 0.0, 0.0)))
        await asyncio.sleep(0.04)
        await peer.queue.put(ManualControlCommand("session-b", 0, "arm"))
        await peer.queue.put(ManualControlCommand("session-b", 1, "drive", ReferenceVelocity(0.0, 0.05, 0.0)))
        await asyncio.sleep(0.04)
        assert wheels.commands[-1] == BodyVelocity(0.0, 0.05, 0.0)
    finally:
        stop_event.set()
        await task


@pytest.mark.asyncio
async def test_status_command_reports_actual_arm_state_without_changing_session():
    peer = FakePeer()
    wheels = FakeWheelController()
    sensor = FakeDistanceSensor()
    runtime = ManualControlRuntime(peer, wheels, sensor, ManualControlLimits(command_timeout_ms=500))
    stop_event = asyncio.Event()
    task = asyncio.create_task(runtime.run(stop_event))
    try:
        await peer.queue.put(ManualControlCommand("session-a", 1, "arm"))
        await asyncio.sleep(0.02)
        await peer.queue.put(ManualControlCommand("session-b", 0, "status"))
        await asyncio.sleep(0.02)
        assert peer.status_messages == [
            ("session-a", 1, True, True),
            ("session-b", 0, True, False),
        ]
        await peer.queue.put(ManualControlCommand("session-b", 1, "disarm"))
        await asyncio.sleep(0.02)
        assert peer.status_messages[-1] == ("session-b", 1, False, True)
    finally:
        stop_event.set()
        await task


@pytest.mark.asyncio
async def test_manual_runtime_allows_arm_ack_round_trip_before_starting_drive_watchdog():
    peer = FakePeer()
    wheels = FakeWheelController()
    sensor = FakeDistanceSensor()
    runtime = ManualControlRuntime(peer, wheels, sensor, ManualControlLimits(command_timeout_ms=100))
    stop_event = asyncio.Event()
    task = asyncio.create_task(runtime.run(stop_event))
    try:
        await peer.queue.put(ManualControlCommand("session-a", 1, "arm"))
        # Longer than the 100 ms motion watchdog: the UI is still waiting for
        # the ARM status acknowledgement and has not started its drive heartbeat.
        await asyncio.sleep(0.3)
        assert runtime._armed is True
        assert peer.status_messages == [("session-a", 1, True, True)]

        await peer.queue.put(ManualControlCommand("session-a", 2, "drive", ReferenceVelocity(0.05, 0.0, 0.0)))
        await asyncio.sleep(0.04)
        assert runtime._armed is True
        assert wheels.commands[-1] == BodyVelocity(0.05, 0.0, 0.0)
    finally:
        stop_event.set()
        await task


@pytest.mark.asyncio
async def test_manual_runtime_disarms_if_no_drive_follows_arm_handshake_grace():
    peer = FakePeer()
    wheels = FakeWheelController()
    sensor = FakeDistanceSensor()
    runtime = ManualControlRuntime(peer, wheels, sensor, ManualControlLimits(command_timeout_ms=100))
    stop_event = asyncio.Event()
    task = asyncio.create_task(runtime.run(stop_event))
    try:
        await peer.queue.put(ManualControlCommand("session-a", 1, "arm"))
        await asyncio.sleep(1.7)
        assert runtime._armed is False
        assert peer.status_messages[-1] == ("session-a", 1, False, True)
    finally:
        stop_event.set()
        await task


def test_manual_runtime_exposes_the_positioning_state_source():
    state = object()
    positioning = type("Positioning", (), {"latest_state": lambda self: state})()
    runtime = ManualControlRuntime(
        FakePeer(),
        FakeWheelController(),
        FakeDistanceSensor(),
        ManualControlLimits(),
        positioning,
    )

    assert runtime.latest_state() is state


@pytest.mark.asyncio
async def test_calibration_request_runs_only_when_disarmed_and_blocks_arming_until_complete():
    peer = FakePeer()
    wheels = FakeWheelController()
    sensor = FakeDistanceSensor()
    calibrator = FakeCalibrator(blocked=True)
    runtime = ManualControlRuntime(
        peer,
        wheels,
        sensor,
        ManualControlLimits(command_timeout_ms=500),
        imu_sensor=FakeImuSensor(),
        imu_calibration_service=ImuCalibrationService(calibrator),
    )
    stop_event = asyncio.Event()
    task = asyncio.create_task(runtime.run(stop_event))
    request = ImuCalibrationRequest("calibration-1", True)
    try:
        await peer.calibration_queue.put(request)
        await asyncio.wait_for(calibrator.started.wait(), timeout=1)
        await wait_until(lambda: any(item[1] == "running" for item in peer.calibration_statuses))

        # A drive arm request cannot take effect during calibration.
        await peer.queue.put(ManualControlCommand("session-a", 1, "arm"))
        await asyncio.sleep(0.03)
        assert runtime._armed is False
        assert not wheels.commands

        calibrator.release.set()
        await wait_until(lambda: any(item[1] == "completed" for item in peer.calibration_statuses))
        assert calibrator.calls == 1
        completed = next(item for item in peer.calibration_statuses if item[1] == "completed")
        assert completed[0] == request.request_id
        assert completed[3].calibration_data_saved is True

        # Once calibration has finished, the normal arm path works again.
        await peer.queue.put(ManualControlCommand("session-a", 2, "arm"))
        await wait_until(lambda: runtime._armed)
    finally:
        stop_event.set()
        await task


@pytest.mark.asyncio
async def test_calibration_request_is_rejected_when_manual_control_is_armed():
    peer = FakePeer()
    wheels = FakeWheelController()
    sensor = FakeDistanceSensor()
    calibrator = FakeCalibrator()
    runtime = ManualControlRuntime(
        peer,
        wheels,
        sensor,
        ManualControlLimits(command_timeout_ms=500),
        imu_sensor=FakeImuSensor(),
        imu_calibration_service=ImuCalibrationService(calibrator),
    )
    stop_event = asyncio.Event()
    task = asyncio.create_task(runtime.run(stop_event))
    try:
        await peer.queue.put(ManualControlCommand("session-a", 1, "arm"))
        await wait_until(lambda: runtime._armed)
        await peer.calibration_queue.put(ImuCalibrationRequest("calibration-armed", True))
        await wait_until(lambda: any(item[1] == "rejected" for item in peer.calibration_statuses))
        assert calibrator.calls == 0
        assert "Disarm" in next(item[2] for item in peer.calibration_statuses if item[1] == "rejected")
    finally:
        stop_event.set()
        await task


@pytest.mark.asyncio
async def test_calibration_request_requires_operator_stationary_confirmation():
    peer = FakePeer()
    wheels = FakeWheelController()
    sensor = FakeDistanceSensor()
    calibrator = FakeCalibrator()
    runtime = ManualControlRuntime(
        peer,
        wheels,
        sensor,
        ManualControlLimits(command_timeout_ms=500),
        imu_sensor=FakeImuSensor(),
        imu_calibration_service=ImuCalibrationService(calibrator),
    )
    stop_event = asyncio.Event()
    task = asyncio.create_task(runtime.run(stop_event))
    try:
        await peer.calibration_queue.put(ImuCalibrationRequest("calibration-no-attestation", False))
        await wait_until(lambda: any(item[1] == "rejected" for item in peer.calibration_statuses))
        assert calibrator.calls == 0
        assert "confirm" in next(item[2] for item in peer.calibration_statuses if item[1] == "rejected").lower()
    finally:
        stop_event.set()
        await task


@pytest.mark.asyncio
async def test_calibration_request_waits_until_imu_startup_finishes():
    class DelayedImuSensor(FakeImuSensor):
        def __init__(self):
            self.start_entered = asyncio.Event()
            self.release_start = asyncio.Event()

        async def start(self):
            self.start_entered.set()
            await self.release_start.wait()

    peer = FakePeer()
    wheels = FakeWheelController()
    sensor = FakeDistanceSensor()
    imu_sensor = DelayedImuSensor()
    calibrator = FakeCalibrator()
    runtime = ManualControlRuntime(
        peer,
        wheels,
        sensor,
        ManualControlLimits(command_timeout_ms=500),
        imu_sensor=imu_sensor,
        imu_calibration_service=ImuCalibrationService(calibrator),
    )
    stop_event = asyncio.Event()
    task = asyncio.create_task(runtime.run(stop_event))
    try:
        await asyncio.wait_for(imu_sensor.start_entered.wait(), timeout=1)
        await peer.calibration_queue.put(ImuCalibrationRequest("calibration-during-startup", True))
        await asyncio.sleep(0.03)
        assert calibrator.calls == 0

        imu_sensor.release_start.set()
        await asyncio.wait_for(calibrator.started.wait(), timeout=1)
        await wait_until(lambda: any(item[1] == "completed" for item in peer.calibration_statuses))
        assert calibrator.calls == 1
    finally:
        imu_sensor.release_start.set()
        stop_event.set()
        await task
