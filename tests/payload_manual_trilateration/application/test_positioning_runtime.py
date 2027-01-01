from __future__ import annotations

import math

import numpy as np
import pytest

from payload.application.positioning_runtime import RangeMotionPositioningRuntime
from payload.domain.body_velocity import BodyVelocity
from payload.domain.imu.measurements import GyroscopeSample
from payload.domain.positioning.events import DistanceSample
from payload.domain.positioning.range_motion_eskf import RangeMotionErrorStateKalmanFilter
from shared.contracts.geometry import Position

ANCHORS = {
    "front-left": Position(-0.25, -0.02, 0.184),
    "front-right": Position(0.25, -0.02, 0.184),
    "back": Position(0.0, -0.354, 0.202),
}
TAG_HEIGHT_M = 0.09
TAG_TO_CHASSIS_OFFSET = (0.012, -0.006, 0.09)


def _range(tag: Position, anchor: Position) -> float:
    return math.dist((tag.x, tag.y, tag.z), (anchor.x, anchor.y, anchor.z))


def _make_runtime():
    estimator = RangeMotionErrorStateKalmanFilter(
        ANCHORS,
        tag_height_m=TAG_HEIGHT_M,
        payload_to_tag_offset_xy_m=TAG_TO_CHASSIS_OFFSET[:2],
        range_std_m=0.02,
        acceleration_noise_std_m_s2=0.1,
        body_velocity_model_std_m_s=0.1,
    )
    runtime = RangeMotionPositioningRuntime(
        estimator,
        payload_to_tag_offset_m=TAG_TO_CHASSIS_OFFSET,
        tag_height_m=TAG_HEIGHT_M,
        max_range_age_us=250_000,
        position_bias_bound_m=(0.02, 0.02),
        yaw_bias_bound_rad=math.pi,
    )
    return runtime, estimator


def _send_bootstrap(runtime: RangeMotionPositioningRuntime, position: Position) -> None:
    for sequence, (anchor_id, anchor) in enumerate(ANCHORS.items(), start=1):
        runtime.process(
            DistanceSample(
                anchor_id,
                _range(position, anchor),
                sequence,
                device_monotonic_us=1_000_000,
                received_at=1.0,
            )
        )


def test_runtime_withholds_chassis_api_until_translation_makes_yaw_observable():
    runtime, estimator = _make_runtime()
    _send_bootstrap(runtime, Position(0.0, 0.0, TAG_HEIGHT_M))

    assert estimator.initialized
    assert not estimator.yaw_initialized
    assert runtime.latest_state() is None
    assert runtime.snapshot.heading.angle_rad is None
    assert runtime.snapshot.heading.variance_rad2 == pytest.approx(math.pi**2 / 3.0)


def test_joint_fusion_publishes_chassis_state_and_full_transformed_covariance():
    runtime, estimator = _make_runtime()
    truth_x = 0.0
    truth_y = 0.0
    true_yaw = 0.6
    command = BodyVelocity(0.1, 0.0, 0.0)
    runtime.set_body_velocity(command)
    _send_bootstrap(runtime, Position(truth_x, truth_y, TAG_HEIGHT_M))

    snapshot = runtime.snapshot
    sequence = 4
    for index in range(1, 41):
        truth_x += command.vx_m_s * math.cos(true_yaw) * 0.1
        truth_y += command.vx_m_s * math.sin(true_yaw) * 0.1
        anchor_id = tuple(ANCHORS)[(index - 1) % len(ANCHORS)]
        anchor = ANCHORS[anchor_id]
        snapshot = runtime.process(
            DistanceSample(
                anchor_id,
                _range(Position(truth_x, truth_y, TAG_HEIGHT_M), anchor),
                sequence,
                device_monotonic_us=1_000_000 + index * 100_000,
                received_at=1.0 + index * 0.1,
            )
        )
        sequence += 1

    state = runtime.latest_state()
    assert state is not None
    assert snapshot.state_estimate is state
    assert state.frame_id == "vtol_gravity_aligned_frame"
    assert state.reference_point == "payload_chassis_origin"
    assert estimator.yaw_initialized
    assert state.yaw_rad == pytest.approx(true_yaw, abs=0.3)
    assert estimator.motion_update_count >= 5
    assert state.published_at_monotonic_ns > 0
    assert state.position_bias_bound_m == pytest.approx((0.02, 0.02))
    assert state.yaw_bias_bound_rad == pytest.approx(math.pi)

    tag_state = estimator.state_vector
    assert tag_state is not None
    offset_x, offset_y = TAG_TO_CHASSIS_OFFSET[:2]
    rotated_x = math.cos(state.yaw_rad) * offset_x - math.sin(state.yaw_rad) * offset_y
    rotated_y = math.sin(state.yaw_rad) * offset_x + math.cos(state.yaw_rad) * offset_y
    assert state.x_m == pytest.approx(tag_state[0] - rotated_x)
    assert state.y_m == pytest.approx(tag_state[1] - rotated_y)
    assert state.vx_m_s == pytest.approx(tag_state[2] + state.yaw_rate_rad_s * rotated_y)
    assert state.vy_m_s == pytest.approx(tag_state[3] - state.yaw_rate_rad_s * rotated_x)

    covariance = np.asarray(state.covariance)
    assert covariance.shape == (6, 6)
    assert np.allclose(covariance, covariance.T, atol=1e-10)
    assert np.linalg.eigvalsh(covariance).min() >= -1e-9
    assert covariance[0, 4] != pytest.approx(0.0) or covariance[1, 4] != pytest.approx(0.0)


def test_stopping_translation_preserves_yaw_but_increases_angular_uncertainty():
    runtime, estimator = _make_runtime()
    truth_x = 0.0
    truth_y = 0.0
    true_yaw = 0.5
    runtime.set_body_velocity(BodyVelocity(0.1, 0.0, 0.0))
    _send_bootstrap(runtime, Position(truth_x, truth_y, TAG_HEIGHT_M))

    for index in range(1, 36):
        truth_x += 0.1 * math.cos(true_yaw) * 0.1
        truth_y += 0.1 * math.sin(true_yaw) * 0.1
        anchor_id = tuple(ANCHORS)[(index - 1) % len(ANCHORS)]
        runtime.process(
            DistanceSample(
                anchor_id,
                _range(Position(truth_x, truth_y, TAG_HEIGHT_M), ANCHORS[anchor_id]),
                index + 3,
                device_monotonic_us=1_000_000 + index * 100_000,
                received_at=1.0 + index * 0.1,
            )
        )

    assert runtime.latest_state() is not None
    stopped_position = Position(truth_x, truth_y, TAG_HEIGHT_M)
    # Flush the last moving setpoint before switching to zero translation.
    runtime.process(
        DistanceSample(
            "front-left",
            _range(stopped_position, ANCHORS["front-left"]),
            30,
            device_monotonic_us=2_500_000,
            received_at=2.5,
        )
    )
    runtime.set_body_velocity(BodyVelocity(0.0, 0.0, 0.0))
    runtime.process(
        DistanceSample(
            "front-left",
            _range(stopped_position, ANCHORS["front-left"]),
            31,
            device_monotonic_us=2_600_000,
            received_at=2.6,
        )
    )
    updates_after_moving_group = estimator.motion_update_count
    # The next timestamp flushes the zero-command group. It must not be used
    # as translational heading information.
    runtime.process(
        DistanceSample(
            "front-left",
            _range(stopped_position, ANCHORS["front-left"]),
            32,
            device_monotonic_us=2_700_000,
            received_at=2.7,
        )
    )

    assert estimator.yaw_initialized
    assert estimator.motion_update_count == updates_after_moving_group
    assert math.isfinite(estimator.state_covariance[4][4])


def test_same_timestamp_ranges_do_not_repeatedly_apply_same_motion_input():
    runtime, estimator = _make_runtime()
    _send_bootstrap(runtime, Position(0.0, 0.0, TAG_HEIGHT_M))
    runtime.set_body_velocity(BodyVelocity(0.1, 0.0, 0.0))
    position = Position(0.02, 0.0, TAG_HEIGHT_M)

    for sequence, (anchor_id, anchor) in enumerate(ANCHORS.items(), start=4):
        runtime.process(
            DistanceSample(
                anchor_id,
                _range(position, anchor),
                sequence,
                device_monotonic_us=1_100_000,
                received_at=1.1,
            )
        )

    assert estimator.motion_update_count <= 1


def test_imu_cannot_republish_a_chassis_state_after_the_last_range_expires():
    runtime, _ = _make_runtime()
    _send_bootstrap(runtime, Position(0.0, 0.0, TAG_HEIGHT_M))
    runtime.set_body_velocity(BodyVelocity(0.1, 0, 0))
    for i in range(1, 41):
        anchor_id = tuple(ANCHORS)[i % len(ANCHORS)]
        runtime.process(
            DistanceSample(
                anchor_id,
                _range(Position(i * 0.01, 0, TAG_HEIGHT_M), ANCHORS[anchor_id]),
                i + 3,
                device_monotonic_us=1_000_000 + i * 100_000,
            )
        )
    assert runtime.latest_state() is not None
    runtime.process_imu(GyroscopeSample(5_240_000_000, 1, (0, 0, 0)))
    assert runtime.latest_state() is not None
    snapshot = runtime.process_imu(GyroscopeSample(5_251_000_000, 2, (0, 0, 0)))
    assert snapshot.status == "waiting_for_fresh_ranges"
    assert snapshot.tag_estimate is snapshot.state_estimate is runtime.latest_state() is None
