import pytest

from payload.infrastructure.imu.configuration import (
    Bno085ImuConfiguration,
    GazeboImuConfiguration,
    parse_imu_configuration,
)


def test_parse_gazebo_imu_configuration_without_redundant_frame_id():
    config = parse_imu_configuration(
        {
            "type": "gazebo",
            "topics": {"inertial": "/payload/imu", "magnetic_field": "/payload/magnetic_field"},
            "reports_hz": {"accelerometer": 100, "gyroscope": 100, "magnetometer": 50},
        }
    )

    assert isinstance(config, GazeboImuConfiguration)
    assert config.inertial_topic == "/payload/imu"
    assert config.magnetic_field_topic == "/payload/magnetic_field"
    assert config.reports.accelerometer_hz == 100
    assert config.reports.gyroscope_hz == 100
    assert config.reports.magnetometer_hz == 50


def test_parse_bno085_i2c_configuration_without_interrupt_gpio():
    config = parse_imu_configuration(
        {"type": "bno085", "i2c": {"address": "0x4B", "frequency_hz": 400_000}}
    )

    assert isinstance(config, Bno085ImuConfiguration)
    assert config.address == 0x4B
    assert config.i2c_frequency_hz == 400_000


def test_imu_configuration_rejects_frame_id_and_interrupt_gpio_as_unsupported():
    with pytest.raises(ValueError, match="unsupported field"):
        parse_imu_configuration(
            {
                "type": "bno085",
                "frame_id": "payload_imu",
                "interrupt_gpio_bcm": 4,
            }
        )


@pytest.mark.parametrize(
    "document",
    [
        {"type": "unsupported"},
        {"type": "gazebo", "topics": {"inertial": "/imu"}},
        {"type": "bno085", "i2c": {"address": "0x40"}},
        {"type": "bno085", "reports_hz": {"gyroscope": 0}},
    ],
)
def test_imu_configuration_rejects_invalid_providers_topics_addresses_and_rates(document):
    with pytest.raises(ValueError):
        parse_imu_configuration(document)
