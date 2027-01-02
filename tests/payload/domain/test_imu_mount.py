import math

import numpy as np
import pytest

from payload.domain.imu.measurements import AccelerometerSample, GyroscopeSample, MagnetometerSample
from payload.domain.imu.mount import ImuCompensator, ImuMount


def test_three_noncommuting_rotations_recover_chassis_axes_for_all_reports():
    # Rx(+90), Ry(-90), Rz(+90) maps (x, y, z) to (z, -y, x).
    mount = ImuMount(rpy_rad=(math.pi / 2, -math.pi / 2, math.pi / 2))
    correction = ImuCompensator(mount)
    gyro = GyroscopeSample(123, 2, (1, 2, 3))
    acceleration = AccelerometerSample(123, 5, (9.81, 0, 0))
    magnetic = MagnetometerSample(123, 1, (-42, 3, 17))

    assert correction.update_gyro(gyro) == pytest.approx((3, -2, 1))
    assert correction.acceleration_at_origin(acceleration) == pytest.approx((0, 0, 9.81))
    assert correction.magnetic_field(magnetic) == pytest.approx((17, -3, -42))
    assert acceleration.acceleration_m_s2 == (9.81, 0, 0)


def test_yaw_turn_removes_only_the_acceleration_of_the_rotated_sensor_arm():
    correction = ImuCompensator(ImuMount(position_m=(0.05, 0.02, 0.08), rpy_rad=(0, 0, math.pi / 2)))
    correction.update_gyro(GyroscopeSample(0, 1, (0, 0, 1.98)))
    correction.update_gyro(GyroscopeSample(10_000_000, 2, (0, 0, 2)))
    # At 2 rad/s and 2 rad/s² the arm contributes (-0.24, 0.02, 0).
    acceleration = AccelerometerSample(10_000_000, 1, (0.02, 0.24, 9.81))
    assert correction.acceleration_at_origin(acceleration) == pytest.approx((0, 0, 9.81))
    moving = AccelerometerSample(11_000_000, 2, (0.22, 0.14, 9.81))
    assert correction.acceleration_at_origin(moving) == pytest.approx((0.1, 0.2, 9.81))


def test_rolling_payload_accounts_for_sensor_height_and_vertical_acceleration():
    correction = ImuCompensator(ImuMount(position_m=(0, 0, 0.1)))
    correction.update_gyro(GyroscopeSample(0, 1, (1.2, 0, 0)))
    correction.update_gyro(GyroscopeSample(50_000_000, 2, (1, 0, 0)))
    acceleration = AccelerometerSample(50_000_000, 2, (0, 0.4, 9.71))
    assert correction.acceleration_at_origin(acceleration) == pytest.approx((0, 0, 9.81))


def test_off_center_imu_rejects_unusable_timing_and_does_not_differentiate_across_gaps():
    correction = ImuCompensator(ImuMount(position_m=(0.1, 0, 0)))
    report = AccelerometerSample(120_000_000, 3, (-0.4, 0, 9.81))
    assert correction.acceleration_at_origin(report) is None
    correction.update_gyro(GyroscopeSample(0, 1, (0, 0, 1)))
    assert correction.acceleration_at_origin(report) is None
    correction.update_gyro(GyroscopeSample(120_000_000, 2, (0, 0, 2)))
    assert correction.update_gyro(GyroscopeSample(119_000_000, 3, (0, 0, 10))) is None
    assert correction.update_gyro(GyroscopeSample(120_000_000, 4, (0, 0, 10))) is None
    assert correction.acceleration_at_origin(AccelerometerSample(119_000_000, 2, (0, 0, 0))) is None
    assert correction.acceleration_at_origin(report) == pytest.approx((0, 0, 9.81))
    correction.reset()
    assert correction.acceleration_at_origin(report) is None


def test_identity_mount_does_not_need_gyro_or_remove_real_acceleration():
    correction = ImuCompensator(ImuMount())
    acceleration = AccelerometerSample(0, 0, (1.2, 0.4, 9.81))
    np.testing.assert_array_equal(correction.acceleration_at_origin(acceleration), acceleration.acceleration_m_s2)


def test_tag_rotation_is_restored_at_the_uwb_reference_point():
    correction = ImuCompensator(ImuMount(position_m=(0.05, 0, 0)))
    correction.update_gyro(GyroscopeSample(0, 1, (0, 0, 1.9)))
    correction.update_gyro(GyroscopeSample(50_000_000, 2, (0, 0, 2)))
    assert correction.planar_rotation_acceleration(50_000_000, (0.012, -0.006)) == pytest.approx((-0.036, 0.048))
