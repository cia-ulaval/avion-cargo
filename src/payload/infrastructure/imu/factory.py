from payload.domain.imu.sensor import ImuSensor
from payload.infrastructure.imu.bno085_sensor import Bno085Sensor
from payload.infrastructure.imu.configuration import Bno085ImuConfiguration, GazeboImuConfiguration, ImuConfiguration
from payload.infrastructure.imu.gazebo_sensor import GazeboImuSensor


def create_imu_sensor(config: ImuConfiguration) -> ImuSensor:
    if isinstance(config, GazeboImuConfiguration):
        return GazeboImuSensor(config)
    if isinstance(config, Bno085ImuConfiguration):
        return Bno085Sensor(config)
    raise TypeError(f"unsupported IMU configuration: {type(config).__name__}")
