import math

import numpy as np
import pytest

from payload.domain.imu.measurements import GyroscopeSample
from payload.domain.imu.mount import ImuCompensator, ImuMount
from payload.domain.imu.tilt import ChassisTilt


def _stationary_attitude(up):
    tilt = ChassisTilt()
    for i in range(21):
        t = i * 10_000_000
        tilt.update_gyro(t, np.zeros(3))
        tilt.observe_gravity(t, 9.81 * up, stopped=True)
    return tilt


def test_gravity_and_magnetic_field_are_leveled_without_changing_yaw():
    roll, pitch = 0.32, -0.19
    up = np.array([-math.sin(pitch), math.cos(pitch) * math.sin(roll), math.cos(pitch) * math.cos(roll)])
    tilt = _stationary_attitude(up)
    vertical = tilt.up_at(200_000_000)
    assert vertical == pytest.approx(up)
    assert tilt.level(9.81 * up, vertical) == pytest.approx([0, 0, 9.81])
    left = np.array([0, math.cos(roll), -math.sin(roll)])
    magnetic = 40 * np.cross(left, up) - 10 * left - 30 * up
    assert tilt.level(magnetic, vertical) == pytest.approx([40, -10, -30])
    # Real horizontal acceleration during travel must survive projection.
    for i in range(21, 121):
        t = i * 10_000_000
        tilt.update_gyro(t, np.zeros(3))
        tilt.observe_gravity(t, 9.81 * up + left, stopped=False)
    assert tilt.level(9.81 * up + left, tilt.up_at(t)) == pytest.approx([0, 1, 9.81])


def test_gravity_propagates_in_the_inverse_body_direction_and_is_invalidated_on_loss():
    tilt = _stationary_attitude(np.array([0, 0, 1]))
    for i in range(21, 42):
        tilt.update_gyro(i * 10_000_000, np.array([1, 0, 0]))
    tilt.update_gyro(420_000_000, np.zeros(3))
    assert tilt.up_at(420_000_000) == pytest.approx((0, math.sin(0.21), math.cos(0.21)))
    assert tilt.up_at(530_000_000) is None
    tilt.update_gyro(530_000_000, np.zeros(3))
    assert tilt.up_at(530_000_000) is None


@pytest.mark.parametrize(
    "omega, acceleration, stopped",
    [
        ((0, 0, 0), (0, 0, 9.81), False),
        ((0, 0, 0.1), (0, 0, 9.81), True),
        ((0, 0, 0), (0, 0, 15), True),
        ((0, 0, 0), (9.81, 0, 0), True),
    ],
)
def test_unreliable_gravity_cannot_initialize_roll_or_pitch(omega, acceleration, stopped):
    tilt = ChassisTilt()
    for i in range(30):
        t = i * 10_000_000
        tilt.update_gyro(t, np.array(omega))
        tilt.observe_gravity(t, np.array(acceleration), stopped=stopped)
        assert tilt.up_at(t) is None


def test_projected_yaw_rate_and_acceleration_include_pitch():
    up = np.array([0.6, 0, 0.8])
    imu = ImuCompensator(ImuMount())
    imu.update_gyro(GyroscopeSample(0, 0, tuple(up * 0.99)))
    imu.update_gyro(GyroscopeSample(10_000_000, 1, tuple(up)))
    assert imu.yaw_kinematics(up) == pytest.approx((1, 1))
    assert imu.planar_rotation_acceleration(10_000_000, (0.1, 0), up) == pytest.approx((-0.1, 0.1))
