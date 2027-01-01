from __future__ import annotations

import math
import time
from dataclasses import dataclass
from typing import AsyncIterator

import numpy as np

from payload.domain.body_velocity import BodyVelocity
from payload.domain.imu.measurements import ImuEvent
from payload.domain.positioning.events import DistanceEvent, DistanceFailure
from payload.domain.positioning.range_motion_eskf import RangeMotionErrorStateKalmanFilter
from shared.contracts.geometry import PositionEstimate
from shared.contracts.payload_planar_state import Covariance6, PayloadPlanarStateEstimate, Quality


@dataclass(frozen=True, slots=True)
class HeadingState:
    """Heading view derived from the joint fusion filter, not a separate estimator."""

    angle_rad: float | None
    variance_rad2: float
    observations: int
    initialized: bool


@dataclass(frozen=True, slots=True)
class RangeMotionPositioningSnapshot:
    tag_estimate: PositionEstimate | None
    heading: HeadingState
    status: str
    last_event_sequence: int | None
    anchors_xy_m: tuple[tuple[str, float, float], ...]
    payload_to_tag_xy_m: tuple[float, float]
    tag_height_m: float
    range_count: int
    rejected_range_count: int
    state_estimate: PayloadPlanarStateEstimate | None
    motion_updates: int
    rejected_motion_updates: int
    heading_initialization_streak: int
    motion_innovation_norm_m_s: float | None
    yaw_rate_variance_rad2_s2: float


class RangeMotionPositioningRuntime:
    """Coordinate the joint UWB, inertial, and wheel-motion fusion filter."""

    def __init__(
        self,
        estimator: RangeMotionErrorStateKalmanFilter,
        *,
        payload_to_tag_offset_m: tuple[float, float, float],
        tag_height_m: float,
        max_range_age_us: int,
        position_bias_bound_m: tuple[float, float],
        yaw_bias_bound_rad: float,
    ) -> None:
        if len(payload_to_tag_offset_m) != 3 or not all(math.isfinite(v) for v in payload_to_tag_offset_m):
            raise ValueError("payload_to_tag_offset_m must contain three finite values")
        if not math.isfinite(tag_height_m):
            raise ValueError("tag_height_m must be finite")
        if isinstance(max_range_age_us, bool) or not isinstance(max_range_age_us, int) or max_range_age_us <= 0:
            raise ValueError("max_range_age_us must be a positive integer")
        if (
            not isinstance(position_bias_bound_m, tuple)
            or len(position_bias_bound_m) != 2
            or any(
                isinstance(value, bool)
                or not isinstance(value, (int, float))
                or not math.isfinite(value)
                or value < 0.0
                for value in position_bias_bound_m
            )
        ):
            raise ValueError("position_bias_bound_m must contain two finite non-negative values")
        if (
            isinstance(yaw_bias_bound_rad, bool)
            or not isinstance(yaw_bias_bound_rad, (int, float))
            or not math.isfinite(yaw_bias_bound_rad)
            or yaw_bias_bound_rad < 0.0
        ):
            raise ValueError("yaw_bias_bound_rad must be finite and non-negative")
        self._estimator = estimator
        self._offset = tuple(float(value) for value in payload_to_tag_offset_m)
        self._tag_height_m = float(tag_height_m)
        self._max_range_age_us = max_range_age_us
        self._position_bias_bound_m = tuple(float(value) for value in position_bias_bound_m)
        self._yaw_bias_bound_rad = float(yaw_bias_bound_rad)
        self._latest: PositionEstimate | None = None
        self._last_event_sequence: int | None = None
        self._latest_state: PayloadPlanarStateEstimate | None = None

    @property
    def snapshot(self) -> RangeMotionPositioningSnapshot:
        return RangeMotionPositioningSnapshot(
            tag_estimate=self._latest,
            heading=self._heading_state(),
            status=self._estimator.status,
            last_event_sequence=self._last_event_sequence,
            anchors_xy_m=self._estimator.anchors_xy_m,
            payload_to_tag_xy_m=self._offset[:2],
            tag_height_m=self._tag_height_m,
            range_count=self._estimator.range_count,
            rejected_range_count=self._estimator.rejected_outliers,
            state_estimate=self.latest_state(),
            motion_updates=self._estimator.motion_update_count,
            rejected_motion_updates=self._estimator.motion_updates_rejected,
            heading_initialization_streak=self._estimator.translation_observability_streak,
            motion_innovation_norm_m_s=self._estimator.last_motion_innovation_norm_m_s,
            yaw_rate_variance_rad2_s2=(
                float(self._estimator.state_covariance[5][5])
                if self._estimator.state_covariance is not None
                else math.pi**2
            ),
        )

    def _heading_state(self) -> HeadingState:
        state = self._estimator.state_vector
        covariance = self._estimator.state_covariance
        initialized = self._estimator.yaw_initialized and state is not None and covariance is not None
        return HeadingState(
            angle_rad=float(state[4]) if initialized else None,
            variance_rad2=float(covariance[4][4]) if covariance is not None else math.pi**2 / 3.0,
            observations=self._estimator.motion_update_count,
            initialized=initialized,
        )

    def latest_state(self) -> PayloadPlanarStateEstimate | None:
        """Return the newest fresh chassis state, or None if it is unavailable."""
        state = self._latest_state
        if state is None:
            return None
        if time.monotonic_ns() - state.published_at_monotonic_ns > self._max_range_age_us * 1_000:
            return None
        return state

    def set_body_velocity(self, velocity: BodyVelocity) -> None:
        """Provide the actual wheel-controller setpoint to the fusion filter."""
        self._estimator.set_body_velocity(velocity)

    def process(self, event: DistanceEvent) -> RangeMotionPositioningSnapshot:
        estimate = self._estimator.update(event)
        if estimate is None:
            if isinstance(event, DistanceFailure) or self._estimator.latest_estimate is None:
                self._latest = None
                self._last_event_sequence = None
                self._latest_state = None
            return self.snapshot

        estimate_is_new = self._latest is None or estimate.sequence > self._latest.sequence
        if estimate_is_new:
            self._latest = estimate
            self._last_event_sequence = estimate.sequence
            self._latest_state = self._make_state_estimate(estimate)
        return self.snapshot

    def process_imu(self, event: ImuEvent) -> RangeMotionPositioningSnapshot:
        """Apply one inertial or magnetic observation and refresh the planar state."""
        estimate = self._estimator.update_imu(event)
        if estimate is None:
            # The filter can expire the last absolute fix on an IMU event.
            self._latest = None
            self._last_event_sequence = None
            self._latest_state = None
        elif self._latest is None or estimate.sequence > self._latest.sequence:
            self._latest = estimate
            self._last_event_sequence = estimate.sequence
            self._latest_state = self._make_state_estimate(estimate)
        return self.snapshot

    async def consume(self, events: AsyncIterator[DistanceEvent]) -> None:
        async for event in events:
            self.process(event)

    def _make_state_estimate(self, estimate: PositionEstimate) -> PayloadPlanarStateEstimate | None:
        state = self._estimator.state_vector
        covariance = self._estimator.state_covariance
        if state is None or covariance is None or not self._estimator.yaw_initialized:
            return None

        tag_x, tag_y, tag_vx, tag_vy, yaw, yaw_rate = state
        offset_x, offset_y, _ = self._offset
        cosine = math.cos(yaw)
        sine = math.sin(yaw)
        rotated_x = cosine * offset_x - sine * offset_y
        rotated_y = sine * offset_x + cosine * offset_y

        chassis_x = tag_x - rotated_x
        chassis_y = tag_y - rotated_y
        chassis_vx = tag_vx + yaw_rate * rotated_y
        chassis_vy = tag_vy - yaw_rate * rotated_x

        # The filter owns the complete joint covariance, including cross terms
        # between UWB position/velocity and translation-derived orientation.
        # Transform that covariance once from tag state to chassis state.
        jacobian = np.array(
            [
                [1.0, 0.0, 0.0, 0.0, rotated_y, 0.0],
                [0.0, 1.0, 0.0, 0.0, -rotated_x, 0.0],
                [0.0, 0.0, 1.0, 0.0, yaw_rate * rotated_x, rotated_y],
                [0.0, 0.0, 0.0, 1.0, yaw_rate * rotated_y, -rotated_x],
                [0.0, 0.0, 0.0, 0.0, 1.0, 0.0],
                [0.0, 0.0, 0.0, 0.0, 0.0, 1.0],
            ],
            dtype=float,
        )
        chassis_covariance = jacobian @ np.asarray(covariance, dtype=float) @ jacobian.T
        chassis_covariance = 0.5 * (chassis_covariance + chassis_covariance.T)
        covariance6: Covariance6 = tuple(
            tuple(float(value) for value in row) for row in chassis_covariance
        )  # type: ignore[assignment]

        yaw_std = math.sqrt(max(0.0, covariance6[4][4]))
        yaw_rate_std = math.sqrt(max(0.0, covariance6[5][5]))
        quality = _combined_quality(estimate.quality, yaw_std, yaw_rate_std)
        return PayloadPlanarStateEstimate(
            sequence=estimate.sequence,
            published_at_monotonic_ns=time.monotonic_ns(),
            frame_id="vtol_gravity_aligned_frame",
            reference_point="payload_chassis_origin",
            x_m=float(chassis_x),
            y_m=float(chassis_y),
            vx_m_s=float(chassis_vx),
            vy_m_s=float(chassis_vy),
            yaw_rad=float(yaw),
            yaw_rate_rad_s=float(yaw_rate),
            covariance=covariance6,
            position_bias_bound_m=self._position_bias_bound_m,
            yaw_bias_bound_rad=self._yaw_bias_bound_rad,
            quality=quality,
        )


def _combined_quality(range_quality: str, yaw_std: float, yaw_rate_std: float) -> Quality:
    if range_quality == "poor" or yaw_std > math.pi / 3.0:
        return "poor"
    if range_quality != "good" or yaw_std > 0.2 or yaw_rate_std > 0.5:
        return "degraded"
    return "good"
