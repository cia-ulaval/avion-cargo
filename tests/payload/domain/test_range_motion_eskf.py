from __future__ import annotations

import math

import numpy as np
import pytest

from payload.domain.body_velocity import BodyVelocity
from payload.domain.imu.measurements import AccelerometerSample, GyroscopeSample, MagnetometerSample
from payload.domain.imu.mount import ImuMount
from payload.domain.positioning.events import DistanceFailure, DistanceSample
from payload.domain.positioning.range_motion_eskf import RangeMotionErrorStateKalmanFilter
from shared.contracts.geometry import Position
from shared.contracts.messages import FailureReason

ANCHORS = {
    "front_left": Position(-0.25, -0.02, 0.184),
    "front_right": Position(0.25, -0.02, 0.184),
    "back": Position(0.0, -0.354, 0.202),
}
TAG_HEIGHT_M = 0.09


def _range(position: Position, anchor: Position) -> float:
    return math.dist(
        (position.x, position.y, position.z),
        (anchor.x, anchor.y, anchor.z),
    )


def _sample(anchor_id: str, distance_m: float, sequence: int, timestamp_us: int) -> DistanceSample:
    return DistanceSample(
        anchor_id,
        distance_m,
        sequence,
        device_monotonic_us=timestamp_us,
        received_at=timestamp_us / 1_000_000,
    )


def _bootstrap(
    estimator: RangeMotionErrorStateKalmanFilter,
    position: Position,
    *,
    timestamp_us: int = 1_000_000,
) -> Position:
    result = None
    for sequence, (anchor_id, anchor) in enumerate(ANCHORS.items(), start=1):
        result = estimator.update(_sample(anchor_id, _range(position, anchor), sequence, timestamp_us))
    assert result is not None
    return result.position


def test_initial_position_is_inferred_from_three_stationary_ranges_without_a_seed():
    truth = Position(0.42, -0.18, TAG_HEIGHT_M)
    estimator = RangeMotionErrorStateKalmanFilter(ANCHORS, tag_height_m=TAG_HEIGHT_M)

    assert estimator.state_vector is None
    assert estimator.update(_sample("back", _range(truth, ANCHORS["back"]), 1, 1_000_000)) is None
    assert estimator.update(_sample("front_right", _range(truth, ANCHORS["front_right"]), 1, 1_010_000)) is None
    estimate = estimator.update(_sample("front_left", _range(truth, ANCHORS["front_left"]), 1, 1_020_000))

    assert estimate is not None
    assert estimate.position.x == pytest.approx(truth.x, abs=1e-6)
    assert estimate.position.y == pytest.approx(truth.y, abs=1e-6)
    assert estimate.position.z == pytest.approx(TAG_HEIGHT_M)
    assert estimator.initialized
    assert estimator.status == "tracking"
    assert estimate.quality == "initialized"
    assert set(estimate.anchor_ids) == set(ANCHORS)
    # Initialization ranges are consumed in the bootstrap, not replayed as
    # additional Kalman updates.
    assert estimate.sequence == 1


def test_each_new_range_is_a_scalar_update_and_covariance_remains_symmetric_psd():
    estimator = RangeMotionErrorStateKalmanFilter(ANCHORS, tag_height_m=TAG_HEIGHT_M)
    _bootstrap(estimator, Position(0.0, 0.0, TAG_HEIGHT_M))
    before = estimator.state_vector
    truth_after_move = Position(0.06, -0.01, TAG_HEIGHT_M)
    event_time = 1_040_000

    result = estimator.update(
        _sample(
            "front_left",
            _range(truth_after_move, ANCHORS["front_left"]),
            2,
            event_time,
        )
    )

    assert result is not None
    assert result.sequence == 2
    assert estimator.state_vector != before
    covariance = np.asarray(estimator.state_covariance)
    assert covariance.shape == (6, 6)
    assert np.allclose(covariance, covariance.T, atol=1e-12)
    assert np.linalg.eigvalsh(covariance).min() >= -1e-10


def test_filter_propagates_velocity_between_independent_range_events():
    estimator = RangeMotionErrorStateKalmanFilter(
        ANCHORS,
        tag_height_m=TAG_HEIGHT_M,
        acceleration_noise_std_m_s2=0.15,
        initial_velocity_std_m_s=2.0,
        outlier_gate_sigma=8.0,
    )
    _bootstrap(estimator, Position(0.0, 0.0, TAG_HEIGHT_M))

    # A single subsequent range contains only radial information. Repeated
    # observations from that same anchor should still move the velocity-aware
    # state without waiting for a three-anchor sweep.
    for sequence, (timestamp, x) in enumerate(
        ((1_050_000, 0.02), (1_100_000, 0.04), (1_150_000, 0.06), (1_200_000, 0.08)),
        start=2,
    ):
        estimator.update(
            _sample(
                "front_left",
                _range(Position(x, 0.0, TAG_HEIGHT_M), ANCHORS["front_left"]),
                sequence,
                timestamp,
            )
        )

    state = estimator.state_vector
    assert state is not None
    assert state[0] > 0.025
    assert state[2] > 0.0


def test_outlier_gate_rejects_a_bad_range_without_publishing_a_new_estimate():
    estimator = RangeMotionErrorStateKalmanFilter(ANCHORS, tag_height_m=TAG_HEIGHT_M)
    _bootstrap(estimator, Position(0.1, 0.02, TAG_HEIGHT_M))
    previous = estimator.latest_estimate

    result = estimator.update(_sample("front_left", 8.0, 2, 1_020_000))

    assert result is previous
    assert estimator.rejected_outliers == 1


def test_initialization_rejects_ranges_outside_the_configured_time_window():
    estimator = RangeMotionErrorStateKalmanFilter(
        ANCHORS,
        tag_height_m=TAG_HEIGHT_M,
        initialization_window_us=100_000,
    )
    truth = Position(0.2, 0.1, TAG_HEIGHT_M)

    estimator.update(_sample("front_left", _range(truth, ANCHORS["front_left"]), 1, 1_000_000))
    estimator.update(_sample("front_right", _range(truth, ANCHORS["front_right"]), 1, 1_050_000))
    result = estimator.update(_sample("back", _range(truth, ANCHORS["back"]), 1, 1_149_000))

    assert result is None
    assert not estimator.initialized
    assert estimator.status == "waiting_for_initial_ranges"
    assert estimator.range_count == 2


def test_failure_event_resets_a_filter_once_its_last_ranges_are_stale():
    estimator = RangeMotionErrorStateKalmanFilter(
        ANCHORS,
        tag_height_m=TAG_HEIGHT_M,
        max_range_age_us=100_000,
    )
    _bootstrap(estimator, Position(0.0, 0.0, TAG_HEIGHT_M))

    result = estimator.update(
        DistanceFailure(
            "front_left",
            FailureReason(code="timeout", message="range timeout"),
            device_monotonic_us=1_100_001,
        )
    )

    assert result is None
    assert estimator.latest_estimate is None
    assert not estimator.initialized
    assert estimator.status == "waiting_for_fresh_ranges"


def test_anchor_geometry_must_span_two_horizontal_dimensions():
    collinear = {
        "a": Position(0.0, 0.0, 0.1),
        "b": Position(1.0, 0.0, 0.2),
        "c": Position(2.0, 0.0, 0.3),
    }
    with pytest.raises(ValueError, match="span two dimensions"):
        RangeMotionErrorStateKalmanFilter(collinear, tag_height_m=TAG_HEIGHT_M)


def test_translation_command_initializes_yaw_with_uncertainty_and_updates_joint_state():
    estimator = RangeMotionErrorStateKalmanFilter(
        ANCHORS,
        tag_height_m=TAG_HEIGHT_M,
        acceleration_noise_std_m_s2=0.1,
        payload_to_tag_offset_xy_m=(0.012, -0.006),
        body_velocity_model_std_m_s=0.1,
    )
    true_yaw = 0.6
    command = BodyVelocity(0.1, 0.0, 0.0)
    estimator.set_body_velocity(command)
    truth_x = 0.0
    truth_y = 0.0

    for sequence, (anchor_id, anchor) in enumerate(ANCHORS.items(), start=1):
        estimator.update(
            _sample(anchor_id, _range(Position(truth_x, truth_y, TAG_HEIGHT_M), anchor), sequence, 1_000_000)
        )
    assert estimator.initialized
    assert not estimator.yaw_initialized

    # The body-frame command and independent UWB displacement are related by
    # the true chassis yaw. One anchor update per timestamp keeps the motion
    # constraint from being counted once per anchor at a shared timestamp.
    sequence = 4
    for index in range(1, 41):
        dt = 0.1
        truth_x += command.vx_m_s * math.cos(true_yaw) * dt
        truth_y += command.vx_m_s * math.sin(true_yaw) * dt
        anchor_id = tuple(ANCHORS)[(index - 1) % len(ANCHORS)]
        anchor = ANCHORS[anchor_id]
        estimator.update(
            _sample(
                anchor_id,
                _range(Position(truth_x, truth_y, TAG_HEIGHT_M), anchor),
                sequence,
                1_000_000 + index * 100_000,
            )
        )
        sequence += 1

    state = estimator.state_vector
    covariance = np.asarray(estimator.state_covariance)
    assert state is not None and estimator.yaw_initialized
    assert estimator.motion_update_count >= 5
    assert abs((state[4] - true_yaw + math.pi) % (2 * math.pi) - math.pi) < 0.3
    assert covariance[4, 4] < math.pi**2 / 3.0
    assert np.allclose(covariance, covariance.T, atol=1e-10)
    assert np.linalg.eigvalsh(covariance).min() >= -1e-9
    # The motion update contributes cross-covariance between velocity and yaw.
    assert abs(covariance[2, 4]) + abs(covariance[3, 4]) > 0.0


def test_motion_constraint_is_applied_once_for_multiple_ranges_at_same_timestamp():
    estimator = RangeMotionErrorStateKalmanFilter(
        ANCHORS,
        tag_height_m=TAG_HEIGHT_M,
        acceleration_noise_std_m_s2=0.1,
        payload_to_tag_offset_xy_m=(0.012, -0.006),
        body_velocity_model_std_m_s=0.1,
    )
    _bootstrap(estimator, Position(0.0, 0.0, TAG_HEIGHT_M))
    estimator.set_body_velocity(BodyVelocity(0.1, 0.0, 0.0))

    timestamp = 1_100_000
    for sequence, (anchor_id, anchor) in enumerate(ANCHORS.items(), start=2):
        estimator.update(_sample(anchor_id, _range(Position(0.02, 0.0, TAG_HEIGHT_M), anchor), sequence, timestamp))
    assert estimator.motion_update_count <= 1


def test_stationary_commands_preserve_yaw_and_allow_angular_covariance_to_grow():
    estimator = RangeMotionErrorStateKalmanFilter(
        ANCHORS,
        tag_height_m=TAG_HEIGHT_M,
        acceleration_noise_std_m_s2=0.1,
        payload_to_tag_offset_xy_m=(0.012, -0.006),
        body_velocity_model_std_m_s=0.1,
    )
    true_yaw = 0.5
    command = BodyVelocity(0.1, 0.0, 0.0)
    estimator.set_body_velocity(command)
    x = y = 0.0
    sequence = 0
    for anchor_id, anchor in ANCHORS.items():
        sequence += 1
        estimator.update(_sample(anchor_id, _range(Position(x, y, TAG_HEIGHT_M), anchor), sequence, 1_000_000))

    # Translate until measured UWB velocity makes the body-command relation
    # observable. One range arrives per timestamp, as in the live feed.
    initialized_at = None
    for index in range(1, 61):
        x += command.vx_m_s * math.cos(true_yaw) * 0.1
        y += command.vx_m_s * math.sin(true_yaw) * 0.1
        anchor_id = tuple(ANCHORS)[(index - 1) % len(ANCHORS)]
        anchor = ANCHORS[anchor_id]
        sequence += 1
        estimator.update(
            _sample(
                anchor_id,
                _range(Position(x, y, TAG_HEIGHT_M), anchor),
                sequence,
                1_000_000 + index * 100_000,
            )
        )
        if estimator.yaw_initialized:
            initialized_at = index
            break

    assert initialized_at is not None

    # Flush the last moving command before applying a stationary setpoint.
    sequence += 1
    estimator.update(
        _sample(
            "front_left",
            _range(Position(x, y, TAG_HEIGHT_M), ANCHORS["front_left"]),
            sequence,
            1_000_000 + (initialized_at + 1) * 100_000,
        )
    )
    estimator.set_body_velocity(BodyVelocity(0.0, 0.0, 0.0))
    # The pending group still carries the moving command. This event closes
    # that group and captures the zero command for the next timestamp.
    sequence += 1
    estimator.update(
        _sample(
            "front_left",
            _range(Position(x, y, TAG_HEIGHT_M), ANCHORS["front_left"]),
            sequence,
            1_000_000 + (initialized_at + 2) * 100_000,
        )
    )
    yaw_before_stop = estimator.state_vector[4]
    covariance_at_stop = estimator.state_covariance[4][4]

    # Continue receiving stationary ranges. The yaw estimate is retained, but
    # angular process noise increases covariance because translation no
    # longer supplies a heading observation.
    for index in range(1, 11):
        sequence += 1
        anchor_id = tuple(ANCHORS)[(index - 1) % len(ANCHORS)]
        anchor = ANCHORS[anchor_id]
        estimator.update(
            _sample(
                anchor_id,
                _range(Position(x, y, TAG_HEIGHT_M), anchor),
                sequence,
                1_000_000 + (initialized_at + 2 + index) * 100_000,
            )
        )

    state = estimator.state_vector
    covariance = np.asarray(estimator.state_covariance)
    assert estimator.yaw_initialized
    assert abs((state[4] - yaw_before_stop + math.pi) % (2.0 * math.pi) - math.pi) < 0.15
    assert covariance[4, 4] > covariance_at_stop
    assert covariance[5, 5] > 0.0
    assert estimator.motion_update_count >= 1
    assert np.allclose(covariance, covariance.T, atol=1e-10)
    assert np.linalg.eigvalsh(covariance).min() >= -1e-9


def test_command_without_measured_translation_does_not_initialize_heading():
    stationary = Position(0.0, 0.0, TAG_HEIGHT_M)
    for seed in range(30):
        rng = np.random.default_rng(seed)
        estimator = RangeMotionErrorStateKalmanFilter(
            ANCHORS,
            tag_height_m=TAG_HEIGHT_M,
            range_std_m=0.03,
            acceleration_noise_std_m_s2=0.1,
            body_velocity_model_std_m_s=0.1,
            minimum_translation_observability_chi2=11.83,
            payload_to_tag_offset_xy_m=(0.012, -0.006),
        )
        # Model a commanded motion with a stalled payload. The command alone
        # must not manufacture a heading from noisy UWB-derived velocity.
        estimator.set_body_velocity(BodyVelocity(0.1, 0.0, 0.0))
        sequence = 0
        for anchor_id, anchor in ANCHORS.items():
            sequence += 1
            estimator.update(
                _sample(
                    anchor_id,
                    _range(stationary, anchor) + rng.normal(0.0, 0.03),
                    sequence,
                    1_000_000,
                )
            )

        for index in range(1, 51):
            anchor_id = tuple(ANCHORS)[(index - 1) % len(ANCHORS)]
            anchor = ANCHORS[anchor_id]
            sequence += 1
            timestamp_us = 1_000_000 + index * 100_000
            estimator.update(
                _sample(
                    anchor_id,
                    _range(stationary, anchor) + rng.normal(0.0, 0.03),
                    sequence,
                    timestamp_us,
                )
            )

        assert not estimator.yaw_initialized
        assert estimator.translation_observability_streak < 3
        assert estimator.state_covariance[4][4] >= math.pi**2 / 3.0


def test_translation_heading_covariance_covers_noisy_async_range_trials():
    absolute_errors = []
    two_sigma_coverage = []
    initialization_times = []
    for seed in range(30):
        rng = np.random.default_rng(seed)
        estimator = RangeMotionErrorStateKalmanFilter(
            ANCHORS,
            tag_height_m=TAG_HEIGHT_M,
            range_std_m=0.03,
            acceleration_noise_std_m_s2=0.1,
            body_velocity_model_std_m_s=0.1,
            minimum_translation_observability_chi2=11.83,
            payload_to_tag_offset_xy_m=(0.012, -0.006),
        )
        command = BodyVelocity(0.1, 0.0, 0.0)
        estimator.set_body_velocity(command)
        true_yaw = 0.6
        x = y = 0.0
        sequence = 0
        for anchor_id, anchor in ANCHORS.items():
            sequence += 1
            estimator.update(
                _sample(
                    anchor_id,
                    _range(Position(x, y, TAG_HEIGHT_M), anchor) + rng.normal(0.0, 0.03),
                    sequence,
                    1_000_000,
                )
            )

        initialized_at = None
        for index in range(1, 61):
            x += command.vx_m_s * math.cos(true_yaw) * 0.1
            y += command.vx_m_s * math.sin(true_yaw) * 0.1
            anchor_id = tuple(ANCHORS)[(index - 1) % len(ANCHORS)]
            anchor = ANCHORS[anchor_id]
            sequence += 1
            estimator.update(
                _sample(
                    anchor_id,
                    _range(Position(x, y, TAG_HEIGHT_M), anchor) + rng.normal(0.0, 0.03),
                    sequence,
                    1_000_000 + index * 100_000,
                )
            )
            if estimator.yaw_initialized and initialized_at is None:
                initialized_at = index * 0.1

        assert estimator.yaw_initialized
        state = np.asarray(estimator.state_vector)
        covariance = np.asarray(estimator.state_covariance)
        error = abs((state[4] - true_yaw + math.pi) % (2.0 * math.pi) - math.pi)
        yaw_std = math.sqrt(covariance[4, 4])
        absolute_errors.append(error)
        two_sigma_coverage.append(error <= 2.0 * yaw_std)
        assert initialized_at is not None
        initialization_times.append(initialized_at)
        assert np.allclose(covariance, covariance.T, atol=1e-10)
        assert np.linalg.eigvalsh(covariance).min() >= -1e-9

    # This validates the modeled noise assumptions in this deterministic
    # simulation, not the real vehicle's yet-to-be-measured tracking error.
    assert sum(two_sigma_coverage) / len(two_sigma_coverage) >= 0.9
    assert float(np.median(initialization_times)) <= 2.5
    assert float(np.median(absolute_errors)) < 0.3


def _make_host_timestamped_tracking_estimator(**kwargs):
    import time

    base_ns = time.monotonic_ns() // 1_000 * 1_000
    estimator = RangeMotionErrorStateKalmanFilter(
        ANCHORS,
        **kwargs,
        tag_height_m=TAG_HEIGHT_M,
        range_std_m=0.02,
        acceleration_noise_std_m_s2=0.1,
        body_velocity_model_std_m_s=0.1,
        payload_to_tag_offset_xy_m=(0.012, -0.006),
    )
    command = BodyVelocity(0.1, 0.0, 0.0)
    estimator.set_body_velocity(command)
    true_yaw = 0.6
    x = y = 0.0

    for sequence, (anchor_id, anchor) in enumerate(ANCHORS.items(), start=1):
        estimator.update(
            DistanceSample(
                anchor_id,
                _range(Position(x, y, TAG_HEIGHT_M), anchor),
                sequence,
                received_at_monotonic_ns=base_ns,
            )
        )

    for index in range(1, 41):
        x += command.vx_m_s * math.cos(true_yaw) * 0.1
        y += command.vx_m_s * math.sin(true_yaw) * 0.1
        anchor_id = tuple(ANCHORS)[(index - 1) % len(ANCHORS)]
        estimator.update(
            DistanceSample(
                anchor_id,
                _range(Position(x, y, TAG_HEIGHT_M), ANCHORS[anchor_id]),
                index + 3,
                received_at_monotonic_ns=base_ns + index * 100_000_000,
            )
        )

    assert estimator.yaw_initialized
    return estimator, base_ns + 4_000_000_000


def test_imu_acceleration_propagates_planar_velocity_between_ranges():
    estimator, base_ns = _make_host_timestamped_tracking_estimator()
    state_before = estimator.state_vector
    assert state_before is not None

    estimator.update_imu(AccelerometerSample(base_ns + 10_000_000, 1, (1.0, 0.0, 9.81)))
    result = estimator.update_imu(AccelerometerSample(base_ns + 110_000_000, 2, (1.0, 0.0, 9.81)))

    state_after = estimator.state_vector
    assert result is not None
    assert state_after is not None
    assert math.hypot(state_after[2] - state_before[2], state_after[3] - state_before[3]) > 0.05
    assert result.position.x != pytest.approx(state_before[0])


def test_imu_gyroscope_propagates_yaw_between_measurements():
    estimator, base_ns = _make_host_timestamped_tracking_estimator()
    yaw_before = estimator.state_vector[4]

    estimator.update_imu(GyroscopeSample(base_ns + 10_000_000, 1, (0.0, 0.0, 0.8)))
    estimator.update_imu(GyroscopeSample(base_ns + 110_000_000, 2, (0.0, 0.0, 0.8)))

    yaw_after = estimator.state_vector[4]
    assert abs((yaw_after - yaw_before + math.pi) % (2.0 * math.pi) - math.pi) > 0.02


def test_magnetometer_corrects_heading_only_after_translation_alignment():
    estimator, base_ns = _make_host_timestamped_tracking_estimator()
    yaw_before = estimator.state_vector[4]

    # The first magnetic observation establishes its arbitrary magnetic-frame
    # offset against the UWB/translation-derived yaw.
    estimator.update_imu(MagnetometerSample(base_ns + 10_000_000, 1, (45.0, 0.0, 20.0)))
    # A subsequent 0.4-rad heading observation should pull the estimate toward
    # the new field direction while retaining the calibrated field magnitude.
    angle = 0.4
    estimator.update_imu(
        MagnetometerSample(
            base_ns + 20_000_000,
            2,
            (45.0 * math.cos(angle), -45.0 * math.sin(angle), 20.0),
        )
    )

    yaw_after = estimator.state_vector[4]
    delta = (yaw_after - yaw_before + math.pi) % (2.0 * math.pi) - math.pi
    assert delta > 0.0
    assert estimator.rejected_magnetic_measurements == 0


def test_magnetometer_rejects_measurements_with_large_field_magnitude_change():
    estimator, base_ns = _make_host_timestamped_tracking_estimator()
    estimator.update_imu(MagnetometerSample(base_ns + 10_000_000, 1, (45.0, 0.0, 20.0)))
    previous = estimator.latest_estimate

    result = estimator.update_imu(MagnetometerSample(base_ns + 20_000_000, 2, (90.0, 0.0, 40.0)))

    assert result is previous
    assert estimator.rejected_magnetic_measurements == 1


def test_eskf_is_invariant_to_imu_mount_during_accelerated_turn_with_an_offset_uwb_tag():
    centered, t0 = _make_host_timestamped_tracking_estimator()
    # Rx(+90), Rz(+90) maps raw (y, z, x) to chassis (x, y, z).
    mount = ImuMount(position_m=(0.05, -0.03, 0.08), rpy_rad=(math.pi / 2, 0, math.pi / 2))
    displaced, t1 = _make_host_timestamped_tracking_estimator(imu_mount=mount)
    for i in range(20):
        dt_ns = (i + 1) * 10_000_000
        rate = 0.7 + i * 0.01
        alpha = 1.0 if i else 0.0
        # Centripetal and tangential terms for (0.05, -0.03) m.
        ax = 0.15 - 0.05 * rate**2 + 0.03 * alpha
        ay = 0.03 * rate**2 + 0.05 * alpha
        centered.update_imu(GyroscopeSample(t0 + dt_ns, i, (0, 0, rate)))
        displaced.update_imu(GyroscopeSample(t1 + dt_ns, i, (0, rate, 0)))
        centered.update_imu(AccelerometerSample(t0 + dt_ns, i, (0.15, 0, 9.81)))
        displaced.update_imu(AccelerometerSample(t1 + dt_ns, i, (ay, 9.81, ax)))
        centered.update_imu(MagnetometerSample(t0 + dt_ns, i, (40, -i * 0.3, -12)))
        displaced.update_imu(MagnetometerSample(t1 + dt_ns, i, (-i * 0.3, -12, 40)))
        np.testing.assert_allclose(displaced.state_vector, centered.state_vector, atol=1e-10)
    np.testing.assert_allclose(displaced.state_covariance, centered.state_covariance, atol=1e-10)
    assert displaced.state_vector[5] > 0.7


def test_acceleration_expires_between_uwb_ranges():
    estimator, t0 = _make_host_timestamped_tracking_estimator()
    estimator.update_imu(AccelerometerSample(t0 + 1_000_000, 1, (1.0, 0, 9.81)))
    before = np.asarray(estimator.state_vector)
    estimator.update_imu(AccelerometerSample(t0 + 210_000_000, 2, (0, 0, 9.81)))
    after = np.asarray(estimator.state_vector)
    assert np.linalg.norm(after[2:4] - before[2:4]) == pytest.approx(0.1)


def test_rejected_gyroscope_does_not_inject_acceleration_through_sensor_offset():
    estimator, t0 = _make_host_timestamped_tracking_estimator(imu_mount=ImuMount(position_m=(0.05, 0, 0)))
    estimator.update_imu(GyroscopeSample(t0, 1, (0, 0, 0)))
    estimator.update_imu(GyroscopeSample(t0 + 10_000_000, 2, (0, 0, 100)))
    before = estimator.state_vector
    estimator.update_imu(AccelerometerSample(t0 + 10_000_000, 1, (0, 0, 9.81)))
    estimator.update_imu(GyroscopeSample(t0 + 20_000_000, 3, (0, 0, 0)))
    assert estimator.state_vector[2:4] == pytest.approx(before[2:4])


def _stopped_with_tilt(pitch):
    mount = ImuMount(position_m=(0.05, 0, 0.06), rpy_rad=(0, 0, math.pi / 2))
    estimator, t0 = _make_host_timestamped_tracking_estimator(imu_mount=mount, tilt_compensation=True)
    estimator.set_body_velocity(BodyVelocity(0, 0, 0))
    point = Position(0.4 * math.cos(0.6), 0.4 * math.sin(0.6), TAG_HEIGHT_M)
    sine, cosine = math.sin(pitch), math.cos(pitch)

    def raw(x, y, z):
        # Level -> chassis -> sensor.
        return (y, sine * z - cosine * x, sine * x + cosine * z)

    # Stop, let UWB velocity settle and observe gravity.
    for i in range(1, 201):
        t = t0 + i * 10_000_000
        if i % 10 == 0:
            for name, anchor in ANCHORS.items():
                estimator.update(DistanceSample(name, _range(point, anchor), 100 + i, received_at_monotonic_ns=t))
        estimator.update_imu(GyroscopeSample(t, i, (0, 0, 0)))
        estimator.update_imu(AccelerometerSample(t, i, raw(0, 0, 9.81)))

    return estimator, t, raw


def test_eskf_on_a_slope_retains_horizontal_acceleration_and_levels_the_magnetic_heading():
    # A pitched chassis and an independent 90-degree yaw of the IMU.
    estimator, t, raw = _stopped_with_tilt(0.32)
    before = np.asarray(estimator.state_vector)
    assert np.linalg.norm(before[2:4]) < 0.01
    estimator.update_imu(MagnetometerSample(t, 1, raw(40, 15, -40)))
    estimator.set_body_velocity(BodyVelocity(0.1, 0, 0))
    for i in range(1, 12):
        now = t + i * 10_000_000
        estimator.update_imu(GyroscopeSample(now, 200 + i, (0, 0, 0)))
        estimator.update_imu(AccelerometerSample(now, 200 + i, raw(1, 0, 9.81)))

    after = np.asarray(estimator.state_vector)
    expected = 0.1 * np.array([math.cos(before[4]), math.sin(before[4])])
    np.testing.assert_allclose(after[2:4] - before[2:4], expected, atol=1e-5)
    estimator.update_imu(MagnetometerSample(now, 2, raw(40, 15, 40)))
    # Same horizontal field and strength. Reversing its vertical component
    # must not change heading.
    assert estimator.state_vector[4] == pytest.approx(after[4])
    assert estimator.rejected_magnetic_measurements == 0


def test_commanded_yaw_ramp_does_not_lock_out_tilt_compensated_gyro():
    estimator, t, raw = _stopped_with_tilt(0.18)
    estimator.set_body_velocity(BodyVelocity(0, 0, 0.8))
    for i in range(1, 21):
        now = t + i * 10_000_000
        estimator.update_imu(GyroscopeSample(now, 200 + i, raw(0, 0, min(0.08 * i, 0.8))))
    assert estimator.state_vector[5] == pytest.approx(0.8, abs=0.03)
    assert estimator.state_vector[4] > 0.68


@pytest.mark.parametrize("spike", [(100, 0, 0), (0, -100, 0), (0, 0, 100), (0, 0, 2.5)])
def test_isolated_gyro_outlier_cannot_corrupt_tilt_or_block_new_acceleration(spike):
    estimator, t, raw = _stopped_with_tilt(0.18)
    estimator.set_body_velocity(BodyVelocity(0.1, 0, 0))
    before = np.asarray(estimator.state_vector)
    for i in range(1, 13):
        now = t + i * 10_000_000
        estimator.update_imu(GyroscopeSample(now, 200 + i, raw(*spike) if i == 1 else (0, 0, 0)))
        estimator.update_imu(AccelerometerSample(now, 200 + i, raw(1, 0, 9.81)))
    expected = 0.1 * np.array([math.cos(before[4]), math.sin(before[4])])
    np.testing.assert_allclose(np.asarray(estimator.state_vector)[2:4] - before[2:4], expected, atol=1e-5)
