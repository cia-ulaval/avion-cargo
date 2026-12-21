from __future__ import annotations

import pytest

from shared.contracts.payload_planar_state import PayloadPlanarStateEstimate


def _estimate(**overrides):
    values = {
        "sequence": 1,
        "published_at_monotonic_ns": 10,
        "frame_id": "vtol_gravity_aligned_frame",
        "reference_point": "payload_chassis_origin",
        "x_m": 0.0,
        "y_m": 0.0,
        "vx_m_s": 0.0,
        "vy_m_s": 0.0,
        "yaw_rad": 0.0,
        "yaw_rate_rad_s": 0.0,
        "covariance": ((0.0,) * 6,) * 6,
        "position_bias_bound_m": (0.02, 0.02),
        "yaw_bias_bound_rad": 0.1,
        "quality": "unknown",
    }
    values.update(overrides)
    return PayloadPlanarStateEstimate(**values)


def test_bias_bounds_are_reported_separately_from_random_covariance():
    estimate = _estimate()

    assert estimate.position_bias_bound_m == (0.02, 0.02)
    assert estimate.yaw_bias_bound_rad == 0.1
    assert estimate.covariance == ((0.0,) * 6,) * 6


def test_explicit_zero_bias_bounds_are_valid():
    estimate = _estimate(position_bias_bound_m=(0.0, 0.0), yaw_bias_bound_rad=0.0)

    assert estimate.position_bias_bound_m == (0.0, 0.0)
    assert estimate.yaw_bias_bound_rad == 0.0


@pytest.mark.parametrize(
    "overrides",
    [
        {"position_bias_bound_m": (0.0,)},
        {"position_bias_bound_m": (-0.01, 0.0)},
        {"position_bias_bound_m": (0.0, float("nan"))},
        {"position_bias_bound_m": (False, 0.0)},
        {"yaw_bias_bound_rad": -0.01},
        {"yaw_bias_bound_rad": float("inf")},
        {"yaw_bias_bound_rad": True},
    ],
)
def test_invalid_bias_bounds_are_rejected(overrides):
    with pytest.raises(ValueError, match="position_bias_bound|bias bounds"):
        _estimate(**overrides)
