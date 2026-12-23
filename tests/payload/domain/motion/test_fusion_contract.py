import math

import pytest

from payload.domain.motion.follower import MotionMode, PathFollower, PositionFix
from payload.domain.motion.geometry import Vec2
from payload.domain.motion.path import Path, PlannedPath
from payload.domain.motion.uncertainty import PositionUncertainty
from shared.contracts.payload_planar_state import PayloadPlanarStateEstimate

# The follower is given a PositionFix. These tests only show that what the fusion contract publishes holds
# everything a PositionFix needs. The conversion lives here on purpose: no production adapter is decided yet.


def _estimate(x_m=0.2, y_m=-0.1, sigma_m=0.01, bias_m=(0.002, 0.004), published_ns=2_500_000_000):
    variance = sigma_m * sigma_m
    zero = (0.0,) * 6
    covariance = (
        (variance, 0.3 * variance, 0.0, 0.0, 0.0, 0.0),
        (0.3 * variance, variance, 0.0, 0.0, 0.0, 0.0),
        zero,
        zero,
        zero,
        zero,
    )
    return PayloadPlanarStateEstimate(
        sequence=7,
        published_at_monotonic_ns=published_ns,
        frame_id="vtol_gravity_aligned_frame",
        reference_point="payload_chassis_origin",
        x_m=x_m,
        y_m=y_m,
        vx_m_s=0.0,
        vy_m_s=0.0,
        yaw_rad=0.1,
        yaw_rate_rad_s=0.0,
        covariance=covariance,
        position_bias_bound_m=bias_m,
        yaw_bias_bound_rad=0.02,
        quality="good",
    )


def _as_position_fix(estimate: PayloadPlanarStateEstimate) -> PositionFix:
    covariance = estimate.covariance
    return PositionFix(
        position=Vec2(estimate.x_m, estimate.y_m),
        uncertainty=PositionUncertainty.from_covariance(
            covariance[0][0],
            covariance[0][1],
            covariance[1][1],
            estimate.position_bias_bound_m[0],
            estimate.position_bias_bound_m[1],
        ),
        timestamp_s=estimate.published_at_monotonic_ns * 1e-9,
    )


def test_a_published_estimate_gives_the_position_fix_that_the_follower_expects():
    fix = _as_position_fix(_estimate())

    assert fix.position == Vec2(0.2, -0.1)
    assert fix.timestamp_s == pytest.approx(2.5)
    assert fix.uncertainty.var_xx == pytest.approx(1e-4)
    assert fix.uncertainty.cov_xy == pytest.approx(3e-5)
    assert (fix.uncertainty.bias_x_m, fix.uncertainty.bias_y_m) == (0.002, 0.004)
    assert fix.uncertainty.worst_std() == pytest.approx(math.sqrt(1.3e-4))


def test_the_follower_moves_on_a_published_estimate_and_keeps_its_bias_in_the_reach():
    plan = PlannedPath(path=Path([Vec2(0.0, 0.0), Vec2(1.0, 0.0)]), cruise_speed_m_s=0.10)
    fix = _as_position_fix(_estimate(x_m=0.3, y_m=0.0, published_ns=1_000_000_000))

    decision = PathFollower(plan).step(1.0, 0.1, fix)

    assert decision.mode is MotionMode.CLOSED_LOOP
    assert decision.velocity.vx_m_s > 0.0
    assert fix.uncertainty.reach_along(Vec2(0.0, 1.0), 3.0) == pytest.approx(0.004 + 3.0 * math.sqrt(1e-4))


def test_a_published_estimate_with_an_impossible_covariance_is_refused_by_the_follower_side():
    estimate = _estimate()
    broken = PayloadPlanarStateEstimate(
        **{**{name: getattr(estimate, name) for name in estimate.__slots__}, "covariance": _negative_variance()}
    )

    with pytest.raises(ValueError):
        _as_position_fix(broken)


def _negative_variance():
    row = (-1e-4, 0.0, 0.0, 0.0, 0.0, 0.0)
    zero = (0.0,) * 6
    return (row, (0.0, 1e-4, 0.0, 0.0, 0.0, 0.0), zero, zero, zero, zero)
