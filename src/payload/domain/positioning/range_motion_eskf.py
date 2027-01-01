from __future__ import annotations

import math
import time
from dataclasses import dataclass
from typing import Mapping

import numpy as np

from payload.domain.body_velocity import BodyVelocity
from payload.domain.imu.measurements import AccelerometerSample, GyroscopeSample, ImuEvent, MagnetometerSample
from payload.domain.imu.mount import ImuCompensator, ImuMount
from payload.domain.imu.tilt import ChassisTilt
from payload.domain.positioning.events import DistanceEvent, DistanceFailure, DistanceSample
from payload.domain.positioning.position_estimator import PositionEstimator
from shared.contracts.geometry import Position, PositionEstimate


@dataclass(frozen=True, slots=True)
class _RangeRecord:
    distance_m: float
    sequence: int
    timestamp_us: int
    sample: DistanceSample


class RangeMotionErrorStateKalmanFilter(PositionEstimator):
    """Fuse asynchronous UWB ranges, IMU reports, and motion constraints.

    The nominal state is ``[x, y, vx, vy, yaw, yaw_rate]`` in
    ``vtol_gravity_aligned_frame``. UWB ranges update tag position; the known
    body-frame velocity setpoint provides a noisy kinematic constraint on tag
    velocity, yaw, and yaw rate. Both update the same six-state covariance.

    The body command is a model input, not a direct velocity measurement. Its
    tracking error is represented by ``body_velocity_model_std_m_s``. The
    motion constraint is applied at most once per distinct ranging timestamp.

    The initial position is *not* supplied. While the payload is stationary,
    the filter collects one recent range from every configured anchor and
    performs a one-time geometric bootstrap. The bootstrap is not reused as
    an ongoing position solver, and those observations are not replayed as EKF
    updates (which would double-count them). Yaw is initialized from the first
    statistically observable translation direction; no zero-yaw assumption is
    published.
    """

    # The manual payload commands up to 1 rad/s. The simulated wheel
    # geometry allows about 2.6 rad/s. Reject gross spikes on all axes
    # before they can rotate the vertical or enter the arm correction.
    MAX_BODY_RATE_RAD_S = 6.0

    def __init__(
        self,
        anchors: Mapping[str, Position],
        *,
        tag_height_m: float,
        range_std_m: float = 0.02,
        acceleration_noise_std_m_s2: float = 0.7,
        initial_velocity_std_m_s: float = 0.5,
        max_range_age_us: int = 250_000,
        initialization_window_us: int = 250_000,
        max_initialization_residual_m: float = 0.12,
        outlier_gate_sigma: float = 5.0,
        body_velocity_model_std_m_s: float = 0.05,
        angular_acceleration_noise_std_rad_s2: float = 0.7,
        initial_yaw_rate_std_rad_s: float = 0.5,
        minimum_translation_observability_chi2: float = 11.83,
        payload_to_tag_offset_xy_m: tuple[float, float] = (0.0, 0.0),
        max_initialization_condition: float = 1e6,
        max_iterations: int = 20,
        imu_mount: ImuMount = ImuMount(),
        tilt_compensation: bool = False,
        imu_acceleration_noise_std_m_s2: float = 0.25,
        imu_gyroscope_noise_std_rad_s: float = 0.03,
        magnetometer_heading_noise_std_rad: float = 0.2,
        magnetometer_norm_relative_tolerance: float = 0.35,
    ) -> None:
        if len(anchors) < 3:
            raise ValueError("at least three anchors are required")
        if not math.isfinite(tag_height_m):
            raise ValueError("tag_height_m must be finite")
        for name, value in (
            ("range_std_m", range_std_m),
            ("acceleration_noise_std_m_s2", acceleration_noise_std_m_s2),
            ("initial_velocity_std_m_s", initial_velocity_std_m_s),
            ("max_initialization_residual_m", max_initialization_residual_m),
            ("outlier_gate_sigma", outlier_gate_sigma),
            ("body_velocity_model_std_m_s", body_velocity_model_std_m_s),
            ("angular_acceleration_noise_std_rad_s2", angular_acceleration_noise_std_rad_s2),
            ("initial_yaw_rate_std_rad_s", initial_yaw_rate_std_rad_s),
            ("minimum_translation_observability_chi2", minimum_translation_observability_chi2),
            ("max_initialization_condition", max_initialization_condition),
            ("imu_acceleration_noise_std_m_s2", imu_acceleration_noise_std_m_s2),
            ("imu_gyroscope_noise_std_rad_s", imu_gyroscope_noise_std_rad_s),
            ("magnetometer_heading_noise_std_rad", magnetometer_heading_noise_std_rad),
            ("magnetometer_norm_relative_tolerance", magnetometer_norm_relative_tolerance),
        ):
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f"{name} must be finite and positive")
        for name, value in (
            ("max_range_age_us", max_range_age_us),
            ("initialization_window_us", initialization_window_us),
        ):
            if isinstance(value, bool) or not isinstance(value, int) or value <= 0:
                raise ValueError(f"{name} must be a positive integer")
        if isinstance(max_iterations, bool) or not isinstance(max_iterations, int) or max_iterations < 1:
            raise ValueError("max_iterations must be a positive integer")

        self._anchors = dict(anchors)
        if any(not isinstance(anchor_id, str) or not anchor_id for anchor_id in self._anchors):
            raise ValueError("anchor IDs must be non-empty strings")
        if any(not isinstance(position, Position) for position in self._anchors.values()):
            raise TypeError("anchor positions must be Position instances")
        self._anchor_ids = tuple(self._anchors)
        anchor_array = np.asarray(
            [[point.x, point.y, point.z] for point in self._anchors.values()],
            dtype=float,
        )
        if not np.isfinite(anchor_array).all():
            raise ValueError("anchor positions must be finite")
        self._anchor_array = anchor_array
        self._anchor_index = {anchor_id: index for index, anchor_id in enumerate(self._anchor_ids)}

        # Validate that the anchor geometry spans both horizontal dimensions
        # of vtol_gravity_aligned_frame.
        centered = anchor_array[:, :2] - np.mean(anchor_array[:, :2], axis=0)
        if np.linalg.matrix_rank(centered, tol=1e-8) < 2:
            raise ValueError("anchor XY projections must span two dimensions")

        self._tag_height_m = float(tag_height_m)
        self._range_std_m = float(range_std_m)
        self._range_variance = self._range_std_m**2
        self._acceleration_variance = float(acceleration_noise_std_m_s2) ** 2
        self._imu_acceleration_variance = float(imu_acceleration_noise_std_m_s2) ** 2
        self._imu_gyroscope_variance = float(imu_gyroscope_noise_std_rad_s) ** 2
        self._magnetometer_heading_variance = float(magnetometer_heading_noise_std_rad) ** 2
        self._magnetometer_norm_relative_tolerance = float(magnetometer_norm_relative_tolerance)
        self._initial_velocity_variance = float(initial_velocity_std_m_s) ** 2
        self._max_range_age_us = max_range_age_us
        self._initialization_window_us = initialization_window_us
        self._max_initialization_residual_m = float(max_initialization_residual_m)
        self._outlier_gate_sigma = float(outlier_gate_sigma)
        self._body_velocity_model_variance = float(body_velocity_model_std_m_s) ** 2
        self._angular_acceleration_variance = float(angular_acceleration_noise_std_rad_s2) ** 2
        self._initial_yaw_rate_variance = float(initial_yaw_rate_std_rad_s) ** 2
        self._minimum_translation_observability_chi2 = float(minimum_translation_observability_chi2)
        if len(payload_to_tag_offset_xy_m) != 2 or not all(
            math.isfinite(value) for value in payload_to_tag_offset_xy_m
        ):
            raise ValueError("payload_to_tag_offset_xy_m must contain two finite values")
        self._payload_to_tag_offset_xy_m = tuple(float(value) for value in payload_to_tag_offset_xy_m)
        self._body_velocity = BodyVelocity(0.0, 0.0, 0.0)
        self._yaw_initialized = False
        self._motion_update_count = 0
        self._motion_updates_rejected = 0
        self._translation_observability_streak = 0
        self._last_motion_update_timestamp_us: int | None = None
        self._pending_motion_timestamp_us: int | None = None
        self._pending_motion_velocity: BodyVelocity | None = None
        self._last_motion_innovation_norm_m_s: float | None = None
        self._max_initialization_condition = float(max_initialization_condition)
        self._max_iterations = max_iterations
        if not isinstance(tilt_compensation, bool):
            raise ValueError("tilt_compensation must be a boolean")
        self._tilt = ChassisTilt() if tilt_compensation else None
        self._imu = ImuCompensator(imu_mount)
        self._acceleration_time_us: int | None = None
        self._last_acceleration_body_xy: np.ndarray | None = None
        self._latest_magnetometer_heading: float | None = None
        self._magnetic_yaw_offset: float | None = None
        self._magnetic_field_norm_reference: float | None = None
        self.rejected_imu_out_of_order = 0
        self.rejected_magnetic_measurements = 0

        self._bootstrap_ranges: dict[str, _RangeRecord] = {}
        self._last_sequence_by_anchor: dict[str, int] = {}
        self._accepted_ranges: dict[str, _RangeRecord] = {}
        self._state: np.ndarray | None = None
        self._covariance: np.ndarray | None = None
        self._state_time_us: int | None = None
        self._latest_estimate: PositionEstimate | None = None
        self._sequence = 0
        self._status = "waiting_for_initial_ranges"
        self.rejected_outliers = 0
        self.rejected_out_of_order = 0
        self.initialization_failures = 0

    @property
    def latest_estimate(self) -> PositionEstimate | None:
        return self._latest_estimate

    @property
    def initialized(self) -> bool:
        return self._state is not None

    @property
    def status(self) -> str:
        return self._status

    @property
    def range_count(self) -> int:
        records = self._accepted_ranges if self.initialized else self._bootstrap_ranges
        if not records:
            return 0
        now_us = self._state_time_us
        if now_us is None:
            now_us = max(record.timestamp_us for record in records.values())
        return sum(now_us - record.timestamp_us <= self._max_range_age_us for record in records.values())

    @property
    def anchor_ids(self) -> tuple[str, ...]:
        return self._anchor_ids

    @property
    def anchors_xy_m(self) -> tuple[tuple[str, float, float], ...]:
        return tuple((anchor_id, float(position.x), float(position.y)) for anchor_id, position in self._anchors.items())

    @property
    def state_vector(self) -> tuple[float, float, float, float, float, float] | None:
        if self._state is None:
            return None
        return tuple(float(value) for value in self._state)  # type: ignore[return-value]

    @property
    def state_covariance(self) -> tuple[tuple[float, ...], ...] | None:
        if self._covariance is None:
            return None
        return tuple(tuple(float(value) for value in row) for row in self._covariance)

    @property
    def yaw_initialized(self) -> bool:
        return self._yaw_initialized

    @property
    def motion_update_count(self) -> int:
        return self._motion_update_count

    @property
    def motion_updates_rejected(self) -> int:
        return self._motion_updates_rejected

    @property
    def translation_observability_streak(self) -> int:
        return self._translation_observability_streak

    @property
    def last_motion_innovation_norm_m_s(self) -> float | None:
        return self._last_motion_innovation_norm_m_s

    def set_body_velocity(self, velocity: BodyVelocity) -> None:
        """Set the body-frame velocity command currently sent to the wheels.

        This is a control input with finite tracking uncertainty, not an
        observed velocity. It never resets the state when the command stops.
        """
        if not isinstance(velocity, BodyVelocity):
            raise TypeError("velocity must be a BodyVelocity")
        self._body_velocity = velocity

    def update(self, event: DistanceEvent) -> PositionEstimate | None:
        if isinstance(event, DistanceFailure):
            timestamp_us = self._event_timestamp_us(event)
            if self.initialized:
                self._expire_filter_if_stale(timestamp_us)
            else:
                self._prune_bootstrap(timestamp_us)
            return self._latest_estimate

        if not isinstance(event, DistanceSample) or event.anchor_id not in self._anchors:
            return self._latest_estimate
        if not math.isfinite(event.distance_m) or event.distance_m <= 0:
            return self._latest_estimate

        previous_sequence = self._last_sequence_by_anchor.get(event.anchor_id)
        if previous_sequence is not None and event.sequence <= previous_sequence:
            return self._latest_estimate
        self._last_sequence_by_anchor[event.anchor_id] = int(event.sequence)
        timestamp_us = self._event_timestamp_us(event)

        if not self.initialized:
            self._collect_initial_range(event, timestamp_us)
            return self._latest_estimate

        assert self._state_time_us is not None
        if timestamp_us < self._state_time_us:
            self.rejected_out_of_order += 1
            return self._latest_estimate

        if timestamp_us - self._state_time_us > self._max_range_age_us:
            # The old state no longer has a fresh measurement supporting it.
            # Restart bootstrap from this fresh sample rather than extrapolating
            # indefinitely from a stale estimate.
            self._reset_filter()
            self._collect_initial_range(event, timestamp_us)
            return self._latest_estimate

        # A set of anchor ranges can share one initiator timestamp. Wait until
        # the next timestamp arrives so every scalar range in that set updates
        # the state before the single motion constraint for the timestamp is
        # applied. Capture the setpoint with the first range of the set.
        self._flush_pending_motion_update(timestamp_us)
        self._predict_to(timestamp_us)
        if not self._measurement_update(event):
            self.rejected_outliers += 1
            return self._latest_estimate

        self._accepted_ranges[event.anchor_id] = _RangeRecord(
            float(event.distance_m), int(event.sequence), timestamp_us, event
        )
        self._expire_accepted_ranges(timestamp_us)
        if self._pending_motion_timestamp_us != timestamp_us:
            self._pending_motion_timestamp_us = timestamp_us
            self._pending_motion_velocity = self._body_velocity
        return self._publish_estimate(event, residual_m=self._last_innovation_abs, quality=self._quality())

    def update_imu(self, event: ImuEvent) -> PositionEstimate | None:
        """Fuse one calibrated individual IMU report.

        Timestamps are host-monotonic observation times. The calibrated
        sensor vectors are transformed once, before planar projection.
        """
        if not isinstance(event, (AccelerometerSample, GyroscopeSample, MagnetometerSample)):
            raise TypeError("event must be an IMU measurement")
        timestamp_us = event.timestamp_monotonic_ns // 1_000

        if self.initialized:
            assert self._state_time_us is not None
            if timestamp_us < self._state_time_us:
                self.rejected_imu_out_of_order += 1
                return self._latest_estimate

            latest_range_us = max((record.timestamp_us for record in self._accepted_ranges.values()), default=None)
            if latest_range_us is None or timestamp_us - latest_range_us > self._max_range_age_us:
                self._reset_filter()
                self._status = "waiting_for_fresh_ranges"
                return None
            # Advance using the previous sample-and-hold input before replacing
            # it with the new report at this timestamp.
            self._flush_pending_motion_update(timestamp_us)
            self._predict_to(timestamp_us)

        if isinstance(event, AccelerometerSample):
            acceleration = self._tag_acceleration(event)
            if acceleration is None:
                self._clear_acceleration()
                return self._latest_estimate
            self._last_acceleration_body_xy = acceleration
            self._acceleration_time_us = timestamp_us
        elif isinstance(event, GyroscopeSample):
            if not self._update_gyro(event):
                return self._latest_estimate
        elif not self._update_magnetometer(event):
            return self._latest_estimate

        if not self.initialized or self._latest_estimate is None:
            return self._latest_estimate

        # Publish an updated estimate even between UWB observations. UWB range
        # freshness remains enforced above; IMU alone cannot keep a stale fix alive.
        self._sequence += 1
        previous = self._latest_estimate
        self._latest_estimate = PositionEstimate(
            position=Position(float(self._state[0]), float(self._state[1]), self._tag_height_m),
            residual_m=previous.residual_m,
            anchor_ids=tuple(sorted(self._accepted_ranges)),
            sequence=self._sequence,
            device_monotonic_us=None,
            epoch_us=None,
            received_at=time.monotonic(),
            covariance_xy_m2=(
                float(self._covariance[0, 0]),
                float(self._covariance[0, 1]),
                float(self._covariance[1, 1]),
            ),
            quality=self._quality(),
        )
        return self._latest_estimate

    def _tag_acceleration(self, event: AccelerometerSample) -> np.ndarray | None:
        origin = self._imu.acceleration_at_origin(event)
        if origin is None:
            return None
        up = None
        if self._tilt is not None:
            if not self._imu.has_fresh_gyro(event.timestamp_monotonic_ns):
                return None
            command = self._body_velocity
            stopped = (
                math.hypot(command.vx_m_s, command.vy_m_s) < 0.01
                and abs(command.yaw_rate_rad_s) < 0.02
                and (self._state is None or np.linalg.norm(self._state[2:4]) < 0.05)
            )
            self._tilt.observe_gravity(event.timestamp_monotonic_ns, origin, stopped=stopped)
            up = self._tilt.up_at(event.timestamp_monotonic_ns)
            if up is None:
                return None
            origin = self._tilt.level(origin, up)
        # Prediction tracks the UWB tag. Publication converts its position
        # and velocity back to the chassis origin exactly once.
        return origin[:2] + self._imu.planar_rotation_acceleration(
            event.timestamp_monotonic_ns, self._payload_to_tag_offset_xy_m, up
        )

    def _update_gyro(self, event: GyroscopeSample) -> bool:
        if math.hypot(*event.angular_velocity_rad_s) > self.MAX_BODY_RATE_RAD_S:
            self._imu.reset()
            self._clear_acceleration()
            return False
        omega = self._imu.update_gyro(event)
        if omega is None:
            self.rejected_imu_out_of_order += 1
            return False

        # Linearize at the previous vertical. Only advance tilt after the
        # innovation gate so one bad report cannot erase a valid alignment.
        up = self._tilt.up_at(event.timestamp_monotonic_ns) if self._tilt is not None else None
        if self._tilt is not None and up is None:
            self._tilt.update_gyro(event.timestamp_monotonic_ns, omega)
            self._clear_acceleration()
            return False
        rate, _ = self._imu.yaw_kinematics(up)
        if self._state is not None:
            assert self._covariance is not None
            # During a commanded start or stop, the constant-rate prediction
            # understates uncertainty. Only widen it for measurements between
            # the predicted and commanded rates. The command cannot turn the
            # estimate on its own.
            innovation = rate - self._state[5]
            requested = self._body_velocity.yaw_rate_rad_s - self._state[5]
            if innovation * requested > 0 and abs(innovation) <= abs(requested):
                self._covariance[5, 5] = max(self._covariance[5, 5], innovation**2)
            if not self._scalar_measurement_update(
                state_index=5,
                measurement=rate,
                variance=self._imu_gyroscope_variance,
                gate_sigma=self._outlier_gate_sigma,
            ):
                self._imu.reset()
                self._clear_acceleration()
                return False
        if self._tilt is not None:
            self._tilt.update_gyro(event.timestamp_monotonic_ns, omega)
        return True

    def _update_magnetometer(self, event: MagnetometerSample) -> bool:
        field = self._imu.magnetic_field(event)
        if self._tilt is not None:
            up = self._tilt.up_at(event.timestamp_monotonic_ns)
            if up is None:
                return False
            field = self._tilt.level(field, up)
        magnitude = float(np.linalg.norm(field))
        if not math.isfinite(magnitude) or math.hypot(field[0], field[1]) < 1e-6:
            self.rejected_magnetic_measurements += 1
            return False
        if self._magnetic_field_norm_reference is None:
            self._magnetic_field_norm_reference = magnitude
        relative_error = abs(magnitude - self._magnetic_field_norm_reference) / self._magnetic_field_norm_reference
        if relative_error > self._magnetometer_norm_relative_tolerance:
            self.rejected_magnetic_measurements += 1
            return False
        # Align magnetic north to the VTOL frame once yaw becomes observable.
        self._latest_magnetometer_heading = math.atan2(-float(field[1]), float(field[0]))
        if self.initialized:
            self._update_magnetic_heading()
        return True

    def _scalar_measurement_update(
        self,
        *,
        state_index: int,
        measurement: float,
        variance: float,
        gate_sigma: float,
    ) -> bool:
        assert self._state is not None and self._covariance is not None
        if not math.isfinite(measurement):
            return False
        jacobian = np.zeros((1, 6), dtype=float)
        jacobian[0, state_index] = 1.0
        innovation = measurement - float(self._state[state_index])
        innovation_variance = float((jacobian @ self._covariance @ jacobian.T)[0, 0] + variance)
        if not math.isfinite(innovation_variance) or innovation_variance <= 0:
            return False
        if abs(innovation) > gate_sigma * math.sqrt(innovation_variance):
            return False
        gain = (self._covariance @ jacobian.T) / innovation_variance
        self._state = self._state + gain[:, 0] * innovation
        self._state[4] = _wrap(float(self._state[4]))
        identity_minus_kh = np.eye(6) - gain @ jacobian
        self._covariance = identity_minus_kh @ self._covariance @ identity_minus_kh.T + variance * (gain @ gain.T)
        self._covariance = self._symmetrize_and_floor(self._covariance)
        return True

    def _update_magnetic_heading(self) -> bool:
        if not self._yaw_initialized or self._latest_magnetometer_heading is None:
            return False
        assert self._state is not None
        if self._magnetic_yaw_offset is None:
            self._magnetic_yaw_offset = _wrap(float(self._state[4]) - self._latest_magnetometer_heading)
            return False
        measured_yaw = _wrap(self._latest_magnetometer_heading + self._magnetic_yaw_offset)
        innovation = _wrap(measured_yaw - float(self._state[4]))
        return self._scalar_measurement_update(
            state_index=4,
            measurement=float(self._state[4]) + innovation,
            variance=self._magnetometer_heading_variance,
            gate_sigma=self._outlier_gate_sigma,
        )

    def _collect_initial_range(self, event: DistanceSample, timestamp_us: int) -> None:
        self._bootstrap_ranges[event.anchor_id] = _RangeRecord(
            float(event.distance_m), int(event.sequence), timestamp_us, event
        )
        self._prune_bootstrap(timestamp_us)
        if len(self._bootstrap_ranges) < 3:
            self._status = "waiting_for_initial_ranges"
            return

        timestamps = [record.timestamp_us for record in self._bootstrap_ranges.values()]
        newest = max(timestamps)
        oldest = min(timestamps)
        if newest - oldest > self._initialization_window_us:
            self._status = "waiting_for_fresh_initial_ranges"
            return

        solution = self._solve_initial_position()
        if solution is None:
            self.initialization_failures += 1
            self._status = "initialization_geometry_or_residual_rejected"
            return

        position_xy, residual_m, covariance_xy = solution
        self._state = np.array([position_xy[0], position_xy[1], 0.0, 0.0, 0.0, 0.0], dtype=float)
        self._covariance = np.zeros((6, 6), dtype=float)
        self._covariance[:2, :2] = covariance_xy
        self._covariance[2, 2] = self._initial_velocity_variance
        self._covariance[3, 3] = self._initial_velocity_variance
        # A uniform yaw prior has circular variance pi^2 / 3. It remains
        # unavailable to consumers until translation makes yaw observable.
        self._covariance[4, 4] = math.pi**2 / 3.0
        self._covariance[5, 5] = self._initial_yaw_rate_variance
        self._yaw_initialized = False
        self._motion_update_count = 0
        self._motion_updates_rejected = 0
        self._translation_observability_streak = 0
        self._last_motion_update_timestamp_us = None
        self._pending_motion_timestamp_us = None
        self._pending_motion_velocity = None
        self._last_motion_innovation_norm_m_s = None
        self._state_time_us = newest
        self._accepted_ranges = dict(self._bootstrap_ranges)
        self._bootstrap_ranges.clear()
        self._status = "tracking"
        # Only the latest bootstrap event is used for output metadata. All
        # bootstrap samples already contributed to the initial state/covariance.
        latest_record = max(self._accepted_ranges.values(), key=lambda record: record.timestamp_us)
        self._publish_estimate(latest_record.sample, residual_m=residual_m, quality="initialized")

    def _solve_initial_position(
        self,
    ) -> tuple[np.ndarray, float, np.ndarray] | None:
        records = [
            self._bootstrap_ranges[anchor_id] for anchor_id in self._anchor_ids if anchor_id in self._bootstrap_ranges
        ]
        if len(records) < 3:
            return None
        anchor_indices = [self._anchor_index[record.sample.anchor_id] for record in records]
        anchors = self._anchor_array[anchor_indices]
        measured = np.asarray([record.distance_m for record in records], dtype=float)
        horizontal = anchors[:, :2]
        vertical = self._tag_height_m - anchors[:, 2]

        base = horizontal[0]
        squared_anchor_distance = np.sum(horizontal**2, axis=1) + vertical**2
        matrix = 2.0 * (horizontal[1:] - base)
        vector = squared_anchor_distance[1:] - squared_anchor_distance[0] - (measured[1:] ** 2 - measured[0] ** 2)
        try:
            start, _residuals, rank, _singular = np.linalg.lstsq(matrix, vector, rcond=None)
        except np.linalg.LinAlgError:
            return None
        if rank < 2 or not np.isfinite(start).all():
            return None

        point = np.asarray(start, dtype=float)
        for _ in range(self._max_iterations):
            delta = point[None, :] - horizontal
            predicted = np.sqrt(np.sum(delta**2, axis=1) + vertical**2)
            predicted = np.maximum(predicted, 1e-9)
            residuals = predicted - measured
            jacobian = delta / predicted[:, None]
            normalized = np.abs(residuals) / self._range_std_m
            weights = np.ones_like(normalized)
            large = normalized > 2.5
            weights[large] = 2.5 / normalized[large]
            sqrt_weights = np.sqrt(weights)
            try:
                step, _residuals, rank, _singular = np.linalg.lstsq(
                    jacobian * sqrt_weights[:, None], residuals * sqrt_weights, rcond=None
                )
            except np.linalg.LinAlgError:
                return None
            if rank < 2 or not np.isfinite(step).all():
                return None
            point -= step
            if float(np.linalg.norm(step)) < 1e-7:
                break

        delta = point[None, :] - horizontal
        predicted = np.sqrt(np.sum(delta**2, axis=1) + vertical**2)
        predicted = np.maximum(predicted, 1e-9)
        residuals = predicted - measured
        rms = float(np.sqrt(np.mean(residuals**2)))
        jacobian = delta / predicted[:, None]
        information = jacobian.T @ jacobian / self._range_variance
        try:
            condition = float(np.linalg.cond(information))
            if not math.isfinite(condition) or condition > self._max_initialization_condition:
                return None
            covariance = np.linalg.inv(information)
        except np.linalg.LinAlgError:
            return None
        if not np.isfinite(point).all() or not np.isfinite(covariance).all():
            return None
        if rms > self._max_initialization_residual_m:
            return None
        covariance *= max(1.0, (rms**2 / self._range_variance))
        covariance = self._symmetrize_and_floor(covariance)
        return point, rms, covariance

    def _clear_acceleration(self) -> None:
        self._last_acceleration_body_xy = None
        self._acceleration_time_us = None

    def _predict_to(self, timestamp_us: int) -> None:
        assert self._state_time_us is not None
        # Split at expiration so a slow or disconnected IMU cannot keep
        # accelerating the vehicle for the entire interval to the next range.
        if self._acceleration_time_us is not None:
            expires_us = self._acceleration_time_us + self._imu.MAX_GYRO_AGE_NS // 1000
            if timestamp_us > expires_us:
                self._predict_interval(expires_us)
                self._clear_acceleration()
        self._predict_interval(timestamp_us)

    def _predict_interval(self, timestamp_us: int) -> None:
        assert self._state is not None and self._covariance is not None and self._state_time_us is not None
        if timestamp_us <= self._state_time_us:
            return
        dt = (timestamp_us - self._state_time_us) / 1_000_000.0
        transition = np.eye(6, dtype=float)
        transition[0, 2] = dt
        transition[1, 3] = dt
        transition[4, 5] = dt
        dt2 = dt * dt
        dt3 = dt2 * dt
        dt4 = dt2 * dt2
        q = self._acceleration_variance + (
            self._imu_acceleration_variance if self._last_acceleration_body_xy is not None else 0.0
        )
        process_noise = np.zeros((6, 6), dtype=float)
        process_noise[:4, :4] = q * np.array(
            [
                [dt4 / 4.0, 0.0, dt3 / 2.0, 0.0],
                [0.0, dt4 / 4.0, 0.0, dt3 / 2.0],
                [dt3 / 2.0, 0.0, dt2, 0.0],
                [0.0, dt3 / 2.0, 0.0, dt2],
            ],
            dtype=float,
        )
        angular_q = self._angular_acceleration_variance
        process_noise[4:6, 4:6] = angular_q * np.array(
            [[dt4 / 4.0, dt3 / 2.0], [dt3 / 2.0, dt2]],
            dtype=float,
        )
        self._state = transition @ self._state
        if self._yaw_initialized and self._last_acceleration_body_xy is not None:
            cosine = math.cos(float(self._state[4]))
            sine = math.sin(float(self._state[4]))
            acceleration_world = np.array(
                [
                    cosine * self._last_acceleration_body_xy[0] - sine * self._last_acceleration_body_xy[1],
                    sine * self._last_acceleration_body_xy[0] + cosine * self._last_acceleration_body_xy[1],
                ],
                dtype=float,
            )
            self._state[:2] += 0.5 * acceleration_world * dt2
            self._state[2:4] += acceleration_world * dt
        self._state[4] = _wrap(float(self._state[4]))
        self._covariance = transition @ self._covariance @ transition.T + process_noise
        self._covariance = self._symmetrize_and_floor(self._covariance)
        self._state_time_us = timestamp_us

    def _measurement_update(self, event: DistanceSample) -> bool:
        assert self._state is not None and self._covariance is not None
        anchor = self._anchors[event.anchor_id]
        dx = self._state[0] - anchor.x
        dy = self._state[1] - anchor.y
        dz = self._tag_height_m - anchor.z
        predicted = math.sqrt(dx * dx + dy * dy + dz * dz)
        if predicted < 1e-9:
            return False
        jacobian = np.zeros((1, 6), dtype=float)
        jacobian[0, 0] = dx / predicted
        jacobian[0, 1] = dy / predicted
        innovation = float(event.distance_m - predicted)
        innovation_variance = float((jacobian @ self._covariance @ jacobian.T)[0, 0] + self._range_variance)
        if not math.isfinite(innovation_variance) or innovation_variance <= 0:
            return False
        if abs(innovation) > self._outlier_gate_sigma * math.sqrt(innovation_variance):
            return False

        gain = (self._covariance @ jacobian.T) / innovation_variance
        self._state = self._state + gain[:, 0] * innovation
        self._state[4] = _wrap(float(self._state[4]))
        identity_minus_kh = np.eye(6) - gain @ jacobian
        self._covariance = identity_minus_kh @ self._covariance @ identity_minus_kh.T + self._range_variance * (
            gain @ gain.T
        )
        self._covariance = self._symmetrize_and_floor(self._covariance)
        self._last_innovation_abs = abs(innovation)
        return True

    def _flush_pending_motion_update(self, next_timestamp_us: int) -> bool:
        """Apply one motion constraint after all ranges at its timestamp.

        The input setpoint is captured with the first range at that timestamp.
        Delaying the constraint until a later timestamp ensures that other
        anchors sharing the same timestamp have already contributed their
        scalar range updates. It also prevents counting one command repeatedly
        for multiple anchors in the same ranging cycle.
        """
        timestamp_us = self._pending_motion_timestamp_us
        command = self._pending_motion_velocity
        if (
            timestamp_us is None
            or command is None
            or next_timestamp_us <= timestamp_us
            or self._last_motion_update_timestamp_us == timestamp_us
        ):
            return False
        self._pending_motion_timestamp_us = None
        self._pending_motion_velocity = None
        self._last_motion_update_timestamp_us = timestamp_us
        return self._apply_translation_motion_update(command)

    def _apply_translation_motion_update(self, command: BodyVelocity) -> bool:
        """Fuse the wheel velocity setpoint as a noisy kinematic constraint."""
        assert self._state is not None and self._covariance is not None
        command_xy = np.asarray([command.vx_m_s, command.vy_m_s], dtype=float)
        command_speed = float(np.linalg.norm(command_xy))
        if command_speed < 0.02:
            self._translation_observability_streak = 0
            return False

        if not self._yaw_initialized:
            # Do not initialize yaw during a commanded in-place turn: the
            # initial velocity-direction relation assumes negligible angular
            # motion of the tag's small chassis lever arm.
            if abs(command.yaw_rate_rad_s) > 0.45:
                self._translation_observability_streak = 0
                return False
            velocity = self._state[2:4].copy()
            speed_squared = float(velocity @ velocity)
            if speed_squared < 0.02**2:
                self._translation_observability_streak = 0
                return False
            # Require the range-derived velocity to be distinguishable from
            # zero before using its direction as heading information. A wheel
            # setpoint alone must not manufacture yaw when the payload is
            # stalled or the ranges only contain noise.
            velocity_covariance = self._covariance[2:4, 2:4]
            try:
                velocity_observability = float(velocity @ np.linalg.solve(velocity_covariance, velocity))
            except np.linalg.LinAlgError:
                self._translation_observability_streak = 0
                return False
            if (
                not math.isfinite(velocity_observability)
                or velocity_observability < self._minimum_translation_observability_chi2
            ):
                self._translation_observability_streak = 0
                return False
            self._translation_observability_streak += 1
            # A single noisy range epoch can create a spurious velocity spike.
            # Require three consecutive, statistically observable translation
            # epochs before turning that direction into a heading estimate.
            if self._translation_observability_streak < 3:
                return False

            yaw = _wrap(math.atan2(float(velocity[1]), float(velocity[0])) - math.atan2(command.vy_m_s, command.vx_m_s))
            derivative = np.zeros(6, dtype=float)
            derivative[2] = -velocity[1] / speed_squared
            derivative[3] = velocity[0] / speed_squared
            yaw_cross_covariance = self._covariance @ derivative
            yaw_variance = float(derivative @ self._covariance @ derivative)
            rotational_velocity_std = math.sqrt(self._initial_yaw_rate_variance) * float(
                np.linalg.norm(self._payload_to_tag_offset_xy_m)
            )
            yaw_variance += (self._body_velocity_model_variance + rotational_velocity_std**2) / command_speed**2
            yaw_variance = min(yaw_variance, math.pi**2 / 3.0)
            self._state[4] = yaw
            self._covariance[:, 4] = yaw_cross_covariance
            self._covariance[4, :] = yaw_cross_covariance
            self._covariance[4, 4] = max(yaw_variance, math.radians(1.0) ** 2)
            self._covariance = self._symmetrize_and_floor(self._covariance)
            self._yaw_initialized = True
            if self._latest_magnetometer_heading is not None:
                self._magnetic_yaw_offset = _wrap(yaw - self._latest_magnetometer_heading)
            cosine = math.cos(yaw)
            sine = math.sin(yaw)
            rotation = np.array([[cosine, -sine], [sine, cosine]], dtype=float)
            expected_velocity = rotation @ command_xy
            self._last_motion_innovation_norm_m_s = float(np.linalg.norm(expected_velocity - velocity))
            self._motion_update_count += 1
            return True

        yaw = float(self._state[4])
        yaw_rate = float(self._state[5])
        cosine = math.cos(yaw)
        sine = math.sin(yaw)
        rotation = np.array([[cosine, -sine], [sine, cosine]], dtype=float)
        quarter_turn = np.array([[0.0, -1.0], [1.0, 0.0]], dtype=float)
        offset = np.asarray(self._payload_to_tag_offset_xy_m, dtype=float)
        rotated_offset = rotation @ offset
        expected_tag_velocity = rotation @ command_xy + yaw_rate * (quarter_turn @ rotated_offset)
        innovation = expected_tag_velocity - self._state[2:4]
        self._last_motion_innovation_norm_m_s = float(np.linalg.norm(innovation))

        jacobian = np.zeros((2, 6), dtype=float)
        jacobian[:, 2:4] = np.eye(2)
        jacobian[:, 4] = -quarter_turn @ (rotation @ command_xy) + yaw_rate * rotated_offset
        jacobian[:, 5] = -(quarter_turn @ rotated_offset)
        measurement_covariance = self._body_velocity_model_variance * np.eye(2, dtype=float)
        innovation_covariance = jacobian @ self._covariance @ jacobian.T + measurement_covariance
        try:
            solved_innovation = np.linalg.solve(innovation_covariance, innovation)
            normalized_innovation_squared = float(innovation @ solved_innovation)
        except np.linalg.LinAlgError:
            self._motion_updates_rejected += 1
            return False

        if (
            not math.isfinite(normalized_innovation_squared)
            or normalized_innovation_squared > self._outlier_gate_sigma**2
        ):
            self._motion_updates_rejected += 1
            return False

        gain = self._covariance @ jacobian.T @ np.linalg.inv(innovation_covariance)
        self._state = self._state + gain @ innovation
        self._state[4] = _wrap(float(self._state[4]))
        identity_minus_kh = np.eye(6, dtype=float) - gain @ jacobian
        self._covariance = (
            identity_minus_kh @ self._covariance @ identity_minus_kh.T + gain @ measurement_covariance @ gain.T
        )
        self._covariance = self._symmetrize_and_floor(self._covariance)
        self._motion_update_count += 1
        return True

    def _publish_estimate(self, event: DistanceSample, *, residual_m: float, quality: str) -> PositionEstimate:
        assert self._state is not None and self._covariance is not None
        self._sequence += 1
        self._latest_estimate = PositionEstimate(
            position=Position(float(self._state[0]), float(self._state[1]), self._tag_height_m),
            residual_m=float(residual_m),
            anchor_ids=tuple(sorted(self._accepted_ranges)),
            sequence=self._sequence,
            device_monotonic_us=event.device_monotonic_us,
            epoch_us=event.epoch_us,
            received_at=event.received_at,
            covariance_xy_m2=(
                float(self._covariance[0, 0]),
                float(self._covariance[0, 1]),
                float(self._covariance[1, 1]),
            ),
            quality=quality,
        )
        return self._latest_estimate

    def _quality(self) -> str:
        assert self._covariance is not None
        position_variance = max(float(self._covariance[0, 0]), float(self._covariance[1, 1]))
        if position_variance < 0.0025:
            return "good"
        if position_variance < 0.04:
            return "degraded"
        return "poor"

    def _expire_filter_if_stale(self, timestamp_us: int) -> None:
        if self._state_time_us is None:
            return
        last_range_us = max((record.timestamp_us for record in self._accepted_ranges.values()), default=None)
        if last_range_us is not None and timestamp_us - last_range_us > self._max_range_age_us:
            self._reset_filter()
            self._status = "waiting_for_fresh_ranges"
        else:
            self._status = "tracking"

    def _expire_accepted_ranges(self, timestamp_us: int) -> None:
        stale = [
            anchor_id
            for anchor_id, record in self._accepted_ranges.items()
            if timestamp_us - record.timestamp_us > self._max_range_age_us
        ]
        for anchor_id in stale:
            self._accepted_ranges.pop(anchor_id, None)

    def _prune_bootstrap(self, timestamp_us: int) -> None:
        if not self._bootstrap_ranges:
            return
        newest = max(timestamp_us, max(record.timestamp_us for record in self._bootstrap_ranges.values()))
        cutoff = newest - self._initialization_window_us
        stale = [anchor_id for anchor_id, record in self._bootstrap_ranges.items() if record.timestamp_us < cutoff]
        for anchor_id in stale:
            self._bootstrap_ranges.pop(anchor_id, None)

    def _reset_filter(self) -> None:
        self._state = None
        self._covariance = None
        self._state_time_us = None
        self._yaw_initialized = False
        self._motion_update_count = 0
        self._motion_updates_rejected = 0
        self._translation_observability_streak = 0
        self._last_motion_update_timestamp_us = None
        self._pending_motion_timestamp_us = None
        self._pending_motion_velocity = None
        self._last_motion_innovation_norm_m_s = None
        self._imu.reset()
        self._clear_acceleration()
        self._magnetic_yaw_offset = None
        self._latest_magnetometer_heading = None
        self._magnetic_field_norm_reference = None
        self._latest_estimate = None
        self._accepted_ranges.clear()
        self._bootstrap_ranges.clear()
        self._status = "waiting_for_initial_ranges"

    @staticmethod
    def _event_timestamp_us(event: DistanceSample | DistanceFailure) -> int:
        if event.received_at_monotonic_ns is not None:
            return int(event.received_at_monotonic_ns // 1_000)
        if event.device_monotonic_us is not None:
            return int(event.device_monotonic_us)
        if event.received_at is not None:
            return int(round(event.received_at * 1_000_000.0))
        return time.monotonic_ns() // 1_000

    @staticmethod
    def _symmetrize_and_floor(matrix: np.ndarray) -> np.ndarray:
        result = 0.5 * (matrix + matrix.T)
        # Remove tiny negative eigenvalues introduced by round-off while
        # retaining the covariance scale of observable and weakly observable
        # directions. This also protects downstream uncertainty rendering.
        values, vectors = np.linalg.eigh(result)
        values = np.maximum(values, 1e-12)
        return (vectors * values) @ vectors.T


def _wrap(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi
