from __future__ import annotations

import asyncio
import concurrent.futures
import importlib
import math
import queue
import threading
import time
from collections.abc import AsyncIterator
from dataclasses import dataclass
from typing import Any

from loguru import logger

from payload.domain.imu.calibration import ImuCalibrationResult
from payload.domain.imu.measurements import AccelerometerSample, GyroscopeSample, ImuEvent, MagnetometerSample
from payload.infrastructure.imu.configuration import Bno085ImuConfiguration


@dataclass(slots=True)
class _CalibrationCommand:
    duration_seconds: float
    future: concurrent.futures.Future[ImuCalibrationResult]


@dataclass(slots=True)
class _ActiveCalibration:
    started_at: float
    deadline: float
    future: concurrent.futures.Future[ImuCalibrationResult]


class Bno085Sensor:
    """Adafruit BNO08x I²C adapter.

    The first-stage Adafruit library does not expose SH-2 report timestamps.
    Events are therefore stamped with host monotonic time when the cached
    library value is polled. A later driver fork can replace this timestamp
    source without changing the domain event API.
    """

    def __init__(self, config: Bno085ImuConfiguration, *, queue_size: int = 512) -> None:
        self._config = config
        self._queue_size = queue_size
        self._queue: asyncio.Queue[ImuEvent | None] | None = None
        self._loop: asyncio.AbstractEventLoop | None = None
        self._thread: threading.Thread | None = None
        self._stop = threading.Event()
        self._ready = threading.Event()
        self._startup_error: BaseException | None = None
        self._running = False
        self._sequences = {"acceleration": 0, "gyro": 0, "magnetic": 0}
        self.dropped_events = 0
        self._bus: Any = None
        self._device: Any = None
        self._calibration_commands: queue.Queue[_CalibrationCommand] = queue.Queue()
        self._active_calibration: _ActiveCalibration | None = None

    async def start(self) -> None:
        if self._running:
            return
        self._loop = asyncio.get_running_loop()
        self._queue = asyncio.Queue(maxsize=self._queue_size)
        self._stop.clear()
        self._ready.clear()
        self._startup_error = None
        self._thread = threading.Thread(target=self._worker, name="payload-bno085", daemon=True)
        self._thread.start()
        ready = await asyncio.to_thread(self._ready.wait, 15.0)
        if not ready:
            self._stop.set()
            thread = self._thread
            if thread is not None:
                await asyncio.to_thread(thread.join, 3.0)
                if thread.is_alive():
                    raise TimeoutError("BNO085 initialization timed out and worker did not stop")
            self._thread = None
            raise TimeoutError("BNO085 initialization timed out")
        if self._startup_error is not None:
            self._stop.set()
            await self.stop()
            raise RuntimeError("Could not initialize BNO085") from self._startup_error
        self._running = True
        logger.info("BNO085 ready on I²C address 0x{:02X}", self._config.address)

    async def stop(self) -> None:
        self._stop.set()
        thread = self._thread
        if thread is not None:
            await asyncio.to_thread(thread.join, 3.0)
            if thread.is_alive():
                raise TimeoutError("BNO085 worker did not stop")
        self._thread = None
        self._running = False
        if self._queue is not None:
            self._offer(None)

    async def events(self) -> AsyncIterator[ImuEvent]:
        if self._queue is None:
            raise RuntimeError("BNO085 must be started before consuming events")
        while True:
            event = await self._queue.get()
            if event is None:
                return
            yield event

    async def calibrate_and_save(self, duration_seconds: float) -> ImuCalibrationResult:
        """Request dynamic calibration on the acquisition thread.

        The BNO085 is already open on the worker thread during normal payload
        operation. Calibration must use that same device instance; opening a
        second I2C handle or pausing acquisition would race the SH-2 report
        stream.
        """
        if duration_seconds <= 0 or not math.isfinite(duration_seconds):
            raise ValueError("duration_seconds must be finite and positive")
        if not self._running:
            raise RuntimeError("BNO085 must be running before calibration can be requested")
        future: concurrent.futures.Future[ImuCalibrationResult] = concurrent.futures.Future()
        self._calibration_commands.put(_CalibrationCommand(duration_seconds, future))
        return await asyncio.wrap_future(future)

    def _create_device(self) -> tuple[Any, Any]:
        board = importlib.import_module("board")
        busio = importlib.import_module("busio")
        bno08x = importlib.import_module("adafruit_bno08x")
        bno08x_i2c = importlib.import_module("adafruit_bno08x.i2c")
        bus = busio.I2C(board.SCL, board.SDA, frequency=self._config.i2c_frequency_hz)
        try:
            device = bno08x_i2c.BNO08X_I2C(bus, address=self._config.address)
            for feature, rate in (
                (bno08x.BNO_REPORT_ACCELEROMETER, self._config.reports.accelerometer_hz),
                (bno08x.BNO_REPORT_GYROSCOPE, self._config.reports.gyroscope_hz),
                (bno08x.BNO_REPORT_MAGNETOMETER, self._config.reports.magnetometer_hz),
            ):
                device.enable_feature(feature, round(1_000_000 / rate))
        except BaseException:
            bus.deinit()
            raise
        return bus, device

    @staticmethod
    def _read_latest(device: Any, property_name: str) -> tuple[float, float, float] | None:
        """Read one cached Adafruit property, tolerating its initial no-report state."""
        missing_report_messages = {
            "acceleration": "No accel report found",
            "gyro": "No gyro report found",
            "magnetic": "No magfield report found",
        }
        try:
            value = getattr(device, property_name)
        except RuntimeError as exc:
            if str(exc).startswith(missing_report_messages[property_name]):
                return None
            raise
        if value is None:
            return None
        return tuple(float(component) for component in value)

    def _worker(self) -> None:
        try:
            self._bus, self._device = self._create_device()
        except BaseException as exc:
            self._startup_error = exc
            self._ready.set()
            return

        self._ready.set()
        # Read gyro first when both reports are due for the same polling cycle.
        intervals = {
            "gyro": 1.0 / self._config.reports.gyroscope_hz,
            "acceleration": 1.0 / self._config.reports.accelerometer_hz,
            "magnetic": 1.0 / self._config.reports.magnetometer_hz,
        }
        due = {name: time.monotonic() for name in intervals}
        properties = {
            "acceleration": ("acceleration", AccelerometerSample),
            "gyro": ("gyro", GyroscopeSample),
            "magnetic": ("magnetic", MagnetometerSample),
        }
        try:
            while not self._stop.is_set():
                self._start_pending_calibration()
                now = time.monotonic()
                for name, interval in intervals.items():
                    if now < due[name]:
                        continue
                    due[name] = max(due[name] + interval, now + interval * 0.05)
                    property_name, event_type = properties[name]
                    vector = self._read_latest(self._device, property_name)
                    if vector is None:
                        continue
                    timestamp = time.monotonic_ns()
                    self._sequences[name] += 1
                    event = event_type(timestamp, self._sequences[name], vector)
                    self._enqueue_from_thread(event)

                self._finish_calibration_if_due()
                next_due = min(due.values())
                self._stop.wait(max(0.0005, min(0.005, next_due - time.monotonic())))
        except BaseException as exc:
            if not self._stop.is_set():
                logger.exception("BNO085 acquisition worker failed")
            self._fail_calibration(exc)
            loop = self._loop
            if loop is not None and not loop.is_closed():
                loop.call_soon_threadsafe(self._offer, None)
        finally:
            self._fail_calibration(RuntimeError("BNO085 stopped before calibration completed"))
            if self._bus is not None:
                try:
                    self._bus.deinit()
                except Exception:
                    logger.debug("BNO085 I²C bus deinitialization failed", exc_info=True)
                self._bus = None
            self._device = None

    def _start_pending_calibration(self) -> None:
        try:
            command = self._calibration_commands.get_nowait()
        except queue.Empty:
            return
        if self._active_calibration is not None:
            command.future.set_exception(RuntimeError("an IMU calibration is already in progress"))
            return
        try:
            self._device.begin_calibration()
        except BaseException as exc:
            command.future.set_exception(exc)
            return
        started = time.monotonic()
        self._active_calibration = _ActiveCalibration(
            started_at=started,
            deadline=started + command.duration_seconds,
            future=command.future,
        )
        logger.info("BNO085 dynamic calibration started for {:.1f}s", command.duration_seconds)

    def _finish_calibration_if_due(self) -> None:
        active = self._active_calibration
        if active is None or time.monotonic() < active.deadline:
            return
        self._active_calibration = None
        try:
            accuracy = int(self._device.calibration_status)
            self._device.save_calibration_data()
            result = ImuCalibrationResult(
                elapsed_seconds=time.monotonic() - active.started_at,
                magnetometer_accuracy=accuracy,
                calibration_data_saved=True,
            )
        except BaseException as exc:
            active.future.set_exception(exc)
        else:
            active.future.set_result(result)
            logger.info("BNO085 calibration data saved; magnetometer accuracy={}", accuracy)

    def _fail_calibration(self, error: BaseException) -> None:
        active = self._active_calibration
        self._active_calibration = None
        if active is not None and not active.future.done():
            active.future.set_exception(error)
        while True:
            try:
                command = self._calibration_commands.get_nowait()
            except queue.Empty:
                break
            if not command.future.done():
                command.future.set_exception(error)

    def _enqueue_from_thread(self, event: ImuEvent) -> None:
        loop = self._loop
        if loop is None or loop.is_closed():
            return
        try:
            loop.call_soon_threadsafe(self._offer, event)
        except RuntimeError:
            return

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
