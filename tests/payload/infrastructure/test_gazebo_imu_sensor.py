from types import SimpleNamespace

from payload.domain.imu.measurements import AccelerometerSample, GyroscopeSample, MagnetometerSample
from payload.infrastructure.imu.configuration import GazeboImuConfiguration, ImuReportRates
from payload.infrastructure.imu.gazebo_sensor import GazeboImuSensor


def _message_vector(x: float, y: float, z: float) -> SimpleNamespace:
    return SimpleNamespace(x=x, y=y, z=z)


def test_gazebo_imu_adapter_uses_acceleration_and_gyro_but_not_orientation():
    sensor = GazeboImuSensor(GazeboImuConfiguration("gazebo", "/imu", "/mag", ImuReportRates()))
    received = []
    sensor._offer_from_thread = received.append
    message = SimpleNamespace(
        linear_acceleration=_message_vector(1.0, 2.0, 9.81),
        angular_velocity=_message_vector(0.1, 0.2, 0.3),
        orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
    )

    sensor._handle_imu_message(message)

    assert len(received) == 2
    assert isinstance(received[0], GyroscopeSample)
    assert isinstance(received[1], AccelerometerSample)
    assert received[0].angular_velocity_rad_s == (0.1, 0.2, 0.3)
    assert received[1].acceleration_m_s2 == (1.0, 2.0, 9.81)
    assert received[0].timestamp_monotonic_ns == received[1].timestamp_monotonic_ns


def test_gazebo_magnetometer_adapter_converts_tesla_to_microtesla():
    sensor = GazeboImuSensor(GazeboImuConfiguration("gazebo", "/imu", "/mag", ImuReportRates()))
    received = []
    sensor._offer_from_thread = received.append
    message = SimpleNamespace(magnetic_field=_message_vector(45e-6, -12e-6, 20e-6))

    sensor._handle_magnetic_message(message)

    assert len(received) == 1
    assert isinstance(received[0], MagnetometerSample)
    assert received[0].magnetic_field_uT == (45.0, -12.0, 20.0)
