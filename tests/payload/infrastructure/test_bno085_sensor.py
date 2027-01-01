from __future__ import annotations

import asyncio
import sys
from types import ModuleType

from payload.domain.imu.measurements import AccelerometerSample, GyroscopeSample
from payload.infrastructure.imu.bno085_sensor import Bno085Sensor
from payload.infrastructure.imu.configuration import Bno085ImuConfiguration, ImuReportRates


class _FakeBus:
    def __init__(self, *args, **kwargs):
        self.args = args
        self.kwargs = kwargs
        self.deinitialized = False

    def deinit(self):
        self.deinitialized = True


class _FakeDevice:
    def __init__(self, bus, address):
        self.bus = bus
        self.address = address
        self.features = []
        self.calibration_started = False
        self.calibration_saved = False

    def enable_feature(self, feature, interval):
        self.features.append((feature, interval))

    def begin_calibration(self):
        self.calibration_started = True

    @property
    def acceleration(self):
        return (0.0, 0.0, 9.81)

    @property
    def gyro(self):
        return (0.0, 0.0, 0.0)

    @property
    def magnetic(self):
        return (20.0, 0.0, 40.0)

    @property
    def calibration_status(self):
        return 3

    def save_calibration_data(self):
        self.calibration_saved = True


def test_bno085_adapter_uses_i2c_and_only_the_three_individual_sensor_reports(monkeypatch):
    board = ModuleType("board")
    board.SCL = object()
    board.SDA = object()
    busio = ModuleType("busio")
    buses = []

    def make_i2c(*args, **kwargs):
        bus = _FakeBus(*args, **kwargs)
        buses.append(bus)
        return bus

    busio.I2C = make_i2c
    bno08x = ModuleType("adafruit_bno08x")
    bno08x.BNO_REPORT_ACCELEROMETER = 1
    bno08x.BNO_REPORT_GYROSCOPE = 2
    bno08x.BNO_REPORT_MAGNETOMETER = 3
    i2c_module = ModuleType("adafruit_bno08x.i2c")
    devices = []

    def make_device(bus, address):
        device = _FakeDevice(bus, address)
        devices.append(device)
        return device

    i2c_module.BNO08X_I2C = make_device
    monkeypatch.setitem(sys.modules, "board", board)
    monkeypatch.setitem(sys.modules, "busio", busio)
    monkeypatch.setitem(sys.modules, "adafruit_bno08x", bno08x)
    monkeypatch.setitem(sys.modules, "adafruit_bno08x.i2c", i2c_module)

    sensor = Bno085Sensor(
        Bno085ImuConfiguration(
            "bno085",
            address=0x4B,
            i2c_frequency_hz=400_000,
            reports=ImuReportRates(100, 100, 50),
        )
    )
    bus, device = sensor._create_device()

    assert bus.kwargs == {"frequency": 400_000}
    assert device.address == 0x4B
    assert device.features == [(1, 10_000), (2, 10_000), (3, 20_000)]
    assert len(devices) == 1
    bus.deinit()
    assert buses[0].deinitialized


def test_bno085_calibration_uses_documented_begin_and_save_calls(monkeypatch):
    sensor = Bno085Sensor(Bno085ImuConfiguration("bno085"))
    bus = _FakeBus()
    device = _FakeDevice(bus, 0x4A)
    monkeypatch.setattr(sensor, "_create_device", lambda: (bus, device))

    async def run():
        await sensor.start()
        try:
            reports = sensor.events()
            gyro = await asyncio.wait_for(anext(reports), timeout=1.0)
            acceleration = await asyncio.wait_for(anext(reports), timeout=1.0)
            assert isinstance(gyro, GyroscopeSample)
            assert isinstance(acceleration, AccelerometerSample)
            assert gyro.timestamp_monotonic_ns <= acceleration.timestamp_monotonic_ns
            assert not device.calibration_started
            return await asyncio.wait_for(sensor.calibrate_and_save(0.01), timeout=1.0)
        finally:
            await sensor.stop()

    result = asyncio.run(run())

    assert device.calibration_started
    assert device.calibration_saved
    assert result.calibration_data_saved
    assert result.magnetometer_accuracy == 3
    assert bus.deinitialized


def test_bno085_adapter_treats_first_missing_report_as_sensor_warmup():
    class Device:
        @property
        def acceleration(self):
            raise RuntimeError("No accel report found, is it enabled?")

    assert Bno085Sensor._read_latest(Device(), "acceleration") is None


def test_bno085_adapter_does_not_hide_other_driver_errors():
    class Device:
        @property
        def acceleration(self):
            raise RuntimeError("I2C transaction failed")

    import pytest

    with pytest.raises(RuntimeError, match="I2C transaction failed"):
        Bno085Sensor._read_latest(Device(), "acceleration")
