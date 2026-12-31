import pytest

from payload.domain.imu.measurements import (
    AccelerometerSample,
    GyroscopeSample,
    MagnetometerSample,
)


@pytest.mark.parametrize(
    "sample",
    [
        lambda: AccelerometerSample(1, 1, (0.0, 0.0, 9.81)),
        lambda: GyroscopeSample(1, 1, (0.0, 0.0, 0.0)),
        lambda: MagnetometerSample(1, 1, (20.0, 0.0, 40.0)),
    ],
)
def test_imu_measurements_accept_finite_three_axis_vectors(sample):
    assert sample() is not None


@pytest.mark.parametrize(
    "factory",
    [
        lambda: AccelerometerSample(-1, 1, (0.0, 0.0, 9.81)),
        lambda: GyroscopeSample(1, -1, (0.0, 0.0, 0.0)),
        lambda: MagnetometerSample(1, 1, (0.0, float("nan"), 0.0)),
        lambda: AccelerometerSample(1, 1, (0.0, 9.81)),
    ],
)
def test_imu_measurements_reject_invalid_timestamps_sequences_and_vectors(factory):
    with pytest.raises(ValueError):
        factory()
