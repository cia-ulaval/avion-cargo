"""Boundary between published chassis state and motion control."""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from payload.domain.motion.follower import FollowerConfig, PositionFix
from payload.domain.motion.geometry import Vec2, require_finite
from payload.domain.motion.uncertainty import PositionUncertainty
from shared.contracts.payload_planar_state import Covariance6, PayloadPlanarStateEstimate, Quality, StateEstimateSource


@dataclass(frozen=True, slots=True)
class MotionEstimate:
    fix: PositionFix
    yaw_rad: float
    yaw_error_rad: float
    quality: Quality


def _validate_covariance(covariance: Covariance6) -> None:
    # Check the joint estimate, including correlations outside the XY block.
    if not isinstance(covariance, tuple) or len(covariance) != 6:
        raise ValueError("expected a 6x6 covariance")
    for row in covariance:
        if not isinstance(row, tuple) or len(row) != 6:
            raise ValueError("expected a 6x6 covariance")
        for value in row:
            require_finite(covariance=value)
    matrix = np.asarray(covariance, dtype=float)
    if np.any(matrix.diagonal() < 0) or not np.allclose(matrix, matrix.T, rtol=1e-9, atol=1e-12):
        raise ValueError("expected symmetric covariance with non-negative variances")
    # Singular covariances are valid. Allow roundoff at a zero eigenvalue.
    eigenvalues = np.linalg.eigvalsh(matrix)
    if not np.isfinite(eigenvalues).all() or eigenvalues[0] < -1e-12:
        raise ValueError("covariance must be positive semi-definite")


def as_position_fix(estimate: PayloadPlanarStateEstimate) -> PositionFix:
    """Keep the original monotonic publication time, covariance and independent bias bounds."""
    if estimate.frame_id != "vtol_gravity_aligned_frame" or estimate.reference_point != "payload_chassis_origin":
        raise ValueError("motion requires the chassis origin in the gravity-aligned VTOL frame")
    for value in (estimate.sequence, estimate.published_at_monotonic_ns):
        if isinstance(value, bool) or not isinstance(value, int) or value < 0:
            raise ValueError("expected a non-negative integer sequence and publication timestamp")
    require_finite(
        vx_m_s=estimate.vx_m_s,
        vy_m_s=estimate.vy_m_s,
        yaw_rad=estimate.yaw_rad,
        yaw_rate_rad_s=estimate.yaw_rate_rad_s,
    )
    cov = estimate.covariance
    _validate_covariance(cov)
    return PositionFix(
        position=Vec2(estimate.x_m, estimate.y_m),
        uncertainty=PositionUncertainty.from_covariance(
            cov[0][0], cov[0][1], cov[1][1], *estimate.position_bias_bound_m
        ),
        timestamp_s=estimate.published_at_monotonic_ns / 1_000_000_000,
    )


class MotionEstimateReader:
    """Read one source on the control clock. Missing or unusable snapshots request a hold."""

    def __init__(self, source: StateEstimateSource, config: FollowerConfig, *, max_yaw_error_rad: float = 0.35):
        require_finite(max_yaw_error_rad=max_yaw_error_rad)
        if max_yaw_error_rad <= 0:
            raise ValueError("max_yaw_error_rad must be positive")
        self._source = source
        self._config = config
        self._max_yaw_error_rad = max_yaw_error_rad
        self._last: PayloadPlanarStateEstimate | None = None

    def read(self, now_s: float) -> MotionEstimate | None:
        # Let a failing sensor service reach the controller's failure/stop handler.
        state = self._source.latest_state()
        if not isinstance(state, PayloadPlanarStateEstimate):
            return None
        try:
            require_finite(now_s=now_s)
            fix = as_position_fix(state)
        except (ValueError, OverflowError, np.linalg.LinAlgError):
            return None
        if fix.timestamp_s > now_s + self._config.future_tolerance_s:
            return None
        if now_s > fix.timestamp_s + self._config.fix_timeout_s:
            return None
        # Polling can see the very same publication more than once. Never refresh its age.
        last = self._last
        if last is not None and state != last:
            if state.sequence <= last.sequence or state.published_at_monotonic_ns <= last.published_at_monotonic_ns:
                return None
        self._last = state
        yaw_error = state.yaw_bias_bound_rad + self._config.sigma_factor * math.sqrt(state.covariance[4][4])
        if state.quality not in ("good", "degraded") or yaw_error > self._max_yaw_error_rad:
            return None
        return MotionEstimate(fix, state.yaw_rad, yaw_error, state.quality)
