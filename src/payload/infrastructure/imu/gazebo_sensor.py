from __future__ import annotations

import asyncio
import threading
import time
from collections.abc import AsyncIterator
from typing import Any

from loguru import logger

from payload.domain.imu.calibration import ImuCalibrationResult
from payload.domain.imu.measurements import AccelerometerSample, GyroscopeSample, ImuEvent, MagnetometerSample
from payload.infrastructure.imu.configuration import GazeboImuConfiguration


class GazeboImuSensor:
    """ROS 2 adapter for Gazebo IMU and magnetometer topics.

    The IMU message orientation is deliberately ignored. Acceleration remains
    gravity-inclusive, and magnetic-field values are converted from Tesla to
    microtesla to match the BNO085 adapter.
    """

    def __init__(self, config: GazeboImuConfiguration, *, queue_size: int = 512) -> None:
        self._config = config
        self._queue_size = queue_size
        self._queue: asyncio.Queue[ImuEvent | None] | None = None
        self._loop: asyncio.AbstractEventLoop | None = None
        self._node: Any = None
        self._executor: Any = None
        self._thread: threading.Thread | None = None
        self._rclpy: Any = None
        self._rclpy_initialized_here = False
        self._sequences = {"acceleration": 0, "gyro": 0, "magnetic": 0}
        self.dropped_events = 0
        self._running = False

    async def start(self) -> None:
        if self._running:
            return
        self._loop = asyncio.get_running_loop()
        self._queue = asyncio.Queue(maxsize=self._queue_size)
        # Set this before starting the executor thread so it cannot observe a
        # false startup state and exit before start() resumes.
        self._running = True
        try:
            await asyncio.to_thread(self._open_ros)
        except BaseException:
            self._running = False
            raise

    def _open_ros(self) -> None:
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import Imu, MagneticField

        self._rclpy = rclpy
        if not rclpy.ok():
            rclpy.init()
            self._rclpy_initialized_here = True
        outer = self

        class ImuNode(Node):
            def __init__(self) -> None:
                super().__init__("payload_gazebo_imu")
                self.create_subscription(Imu, outer._config.inertial_topic, self.on_imu, qos_profile_sensor_data)
                self.create_subscription(
                    MagneticField, outer._config.magnetic_field_topic, self.on_magnetic, qos_profile_sensor_data
                )

            def on_imu(self, message: Any) -> None:
                outer._handle_imu_message(message)

            def on_magnetic(self, message: Any) -> None:
                outer._handle_magnetic_message(message)

        self._node = ImuNode()
        self._executor = SingleThreadedExecutor()
        self._executor.add_node(self._node)
        self._thread = threading.Thread(target=self._spin, name="payload-gazebo-imu", daemon=True)
        self._thread.start()

    def _handle_imu_message(self, message: Any) -> None:
        timestamp = time.monotonic_ns()
        self._sequences["acceleration"] += 1
        self._sequences["gyro"] += 1
        # Use the angular rate from this packet for its lever-arm correction.
        self._offer_from_thread(
            GyroscopeSample(
                timestamp,
                self._sequences["gyro"],
                (message.angular_velocity.x, message.angular_velocity.y, message.angular_velocity.z),
            )
        )
        self._offer_from_thread(
            AccelerometerSample(
                timestamp,
                self._sequences["acceleration"],
                (message.linear_acceleration.x, message.linear_acceleration.y, message.linear_acceleration.z),
            )
        )

    def _handle_magnetic_message(self, message: Any) -> None:
        self._sequences["magnetic"] += 1
        scale = 1_000_000.0  # ROS MagneticField is Tesla; domain uses µT.
        self._offer_from_thread(
            MagnetometerSample(
                time.monotonic_ns(),
                self._sequences["magnetic"],
                (
                    message.magnetic_field.x * scale,
                    message.magnetic_field.y * scale,
                    message.magnetic_field.z * scale,
                ),
            )
        )

    def _spin(self) -> None:
        try:
            while self._running:
                self._executor.spin_once(timeout_sec=0.1)
        except Exception:
            if self._running:
                logger.exception("Gazebo IMU ROS executor failed")
                self._offer_from_thread_safely(None)

    def _offer_from_thread(self, event: ImuEvent) -> None:
        loop = self._loop
        if loop is not None and not loop.is_closed():
            loop.call_soon_threadsafe(self._offer, event)

    def _offer_from_thread_safely(self, event: ImuEvent | None) -> None:
        loop = self._loop
        if loop is not None and not loop.is_closed():
            try:
                loop.call_soon_threadsafe(self._offer, event)
            except RuntimeError:
                pass

    def _offer(self, event: ImuEvent | None) -> None:
        queue = self._queue
        if queue is None:
            return
        if queue.full():
            self.dropped_events += 1
            try:
                queue.get_nowait()
            except asyncio.QueueEmpty:
                pass
        queue.put_nowait(event)

    async def events(self) -> AsyncIterator[ImuEvent]:
        if self._queue is None:
            raise RuntimeError("Gazebo IMU must be started before consuming events")
        while True:
            event = await self._queue.get()
            if event is None:
                return
            yield event

    async def calibrate_and_save(self, duration_seconds: float) -> ImuCalibrationResult:
        """Exercise the calibration request lifecycle in simulation.

        Gazebo already supplies synthetic sensor measurements and has no SH-2
        DCD store. This simulates the requested calibration interval and reports
        that no physical-device calibration record was written.
        """
        if not self._running:
            raise RuntimeError("Gazebo IMU must be running before calibration can be requested")
        if duration_seconds <= 0:
            raise ValueError("duration_seconds must be positive")
        started = time.monotonic()
        await asyncio.sleep(duration_seconds)
        return ImuCalibrationResult(
            elapsed_seconds=time.monotonic() - started,
            magnetometer_accuracy=None,
            calibration_data_saved=False,
        )

    async def stop(self) -> None:
        self._running = False
        if self._executor is not None:
            await asyncio.to_thread(self._executor.shutdown, timeout_sec=1.0)
        if self._thread is not None:
            await asyncio.to_thread(self._thread.join, 2.0)
            if self._thread.is_alive():
                raise TimeoutError("Gazebo IMU executor did not stop")
            self._thread = None
        if self._node is not None:
            self._node.destroy_node()
            self._node = None
        self._executor = None
        if self._rclpy_initialized_here and self._rclpy is not None:
            if self._rclpy.ok():
                self._rclpy.shutdown()
            self._rclpy_initialized_here = False
        self._offer(None)
