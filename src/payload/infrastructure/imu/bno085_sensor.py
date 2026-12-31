from __future__ import annotations

import asyncio
import importlib
import math
import threading
import time
from collections.abc import AsyncIterator
from typing import Any

from loguru import logger

from payload.domain.imu.calibration import ImuCalibrationResult
from payload.domain.imu.measurements import AccelerometerSample, GyroscopeSample, ImuEvent, MagnetometerSample
from payload.infrastructure.imu.configuration import Bno085ImuConfiguration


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
        if self._running:
            raise RuntimeError("calibration must run before starting the BNO085 event worker")
        if duration_seconds <= 0 or not math.isfinite(duration_seconds):
            raise ValueError("duration_seconds must be finite and positive")
        return await asyncio.to_thread(self._calibrate_and_save_sync, duration_seconds)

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
        intervals = {
            "acceleration": 1.0 / self._config.reports.accelerometer_hz,
            "gyro": 1.0 / self._config.reports.gyroscope_hz,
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
                next_due = min(due.values())
                self._stop.wait(max(0.0005, min(0.005, next_due - time.monotonic())))
        except BaseException:
            if not self._stop.is_set():
                logger.exception("BNO085 acquisition worker failed")
                loop = self._loop
                if loop is not None and not loop.is_closed():
                    loop.call_soon_threadsafe(self._offer, None)
        finally:
            if self._bus is not None:
                try:
                    self._bus.deinit()
                except Exception:
                    logger.debug("BNO085 I²C bus deinitialization failed", exc_info=True)
                self._bus = None
            self._device = None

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

    def _calibrate_and_save_sync(self, duration_seconds: float) -> ImuCalibrationResult:
        bus = None
        try:
            bus, device = self._create_device()
            device.begin_calibration()
            started = time.monotonic()
            deadline = started + duration_seconds
            # Access calibrated reports while the SH-2 calibration process runs;
            # this drains the BNO085's I²C report queue in the same thread.
            while time.monotonic() < deadline:
                # The library raises until the first report of each enabled
                # feature arrives. Treat that initial warm-up as normal.
                self._read_latest(device, "acceleration")
                self._read_latest(device, "gyro")
                self._read_latest(device, "magnetic")
                time.sleep(min(0.02, max(0.0, deadline - time.monotonic())))
            accuracy = int(device.calibration_status)
            device.save_calibration_data()
            return ImuCalibrationResult(
                elapsed_seconds=time.monotonic() - started,
                magnetometer_accuracy=accuracy,
                calibration_data_saved=True,
            )
        finally:
            if bus is not None:
                bus.deinit()
