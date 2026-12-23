import math

import pytest

from payload.domain.motion.geometry import Vec2
from payload.domain.motion.uncertainty import PositionUncertainty


def test_isotropic_uncertainty_is_the_same_in_every_direction():
    uncertainty = PositionUncertainty.unbiased_isotropic(0.02)

    for angle in (0.0, 0.7, 2.0, -1.3):
        assert uncertainty.std_along(Vec2(math.cos(angle), math.sin(angle))) == pytest.approx(0.02)
    assert uncertainty.worst_std() == pytest.approx(0.02)


def test_spread_along_a_direction_follows_the_covariance_axes():
    uncertainty = PositionUncertainty.unbiased(0.02**2, 0.0, 0.01**2)

    assert uncertainty.std_along(Vec2(1.0, 0.0)) == pytest.approx(0.02)
    assert uncertainty.std_along(Vec2(0.0, 5.0)) == pytest.approx(0.01)
    assert uncertainty.std_along(Vec2(1.0, 1.0)) == pytest.approx(math.sqrt(0.5 * 0.02**2 + 0.5 * 0.01**2))
    assert uncertainty.worst_std() == pytest.approx(0.02)


def test_correlated_errors_are_larger_along_their_common_direction():
    uncertainty = PositionUncertainty.unbiased(1e-4, 0.9e-4, 1e-4)

    along = uncertainty.std_along(Vec2(1.0, 1.0))
    across = uncertainty.std_along(Vec2(1.0, -1.0))

    assert along == pytest.approx(math.sqrt(1.9e-4))
    assert across == pytest.approx(math.sqrt(0.1e-4))
    assert uncertainty.worst_std() == pytest.approx(along)


@pytest.mark.parametrize(
    "covariance",
    [
        (-1e-4, 0.0, 1e-4),
        (1e-4, 0.0, -1e-4),
        (1e-4, 2e-4, 1e-4),
        (math.nan, 0.0, 1e-4),
        (0.0, 1e-10, 0.0),
        (0.0, 1e-10, 1e-4),
        (1e-8, 1e-5, 1e-8),
    ],
)
def test_covariance_that_cannot_exist_is_rejected(covariance):
    with pytest.raises(ValueError):
        PositionUncertainty.unbiased(*covariance)


def test_an_unbiased_uncertainty_states_that_the_bias_is_zero():
    isotropic = PositionUncertainty.unbiased_isotropic(0.02)
    general = PositionUncertainty.unbiased(0.02**2, 0.0, 0.01**2)

    assert (isotropic.bias_x_m, isotropic.bias_y_m) == (0.0, 0.0)
    assert (general.bias_x_m, general.bias_y_m) == (0.0, 0.0)
    assert isotropic.worst_std() == pytest.approx(0.02)
    assert general.std_along(Vec2(1.0, 0.0)) == pytest.approx(0.02)


def test_a_bias_must_always_be_stated():
    with pytest.raises(TypeError):
        PositionUncertainty(1e-4, 0.0, 1e-4)
    with pytest.raises(TypeError):
        PositionUncertainty.from_covariance(1e-4, 0.0, 1e-4)
    assert not hasattr(PositionUncertainty, "isotropic")


def test_the_bias_bounds_are_kept_as_given():
    uncertainty = PositionUncertainty.from_covariance(1e-4, 0.0, 1e-4, 0.015, 0.004)

    assert (uncertainty.bias_x_m, uncertainty.bias_y_m) == (0.015, 0.004)


@pytest.mark.parametrize(
    "bias", [(-1e-3, 0.0), (0.0, -1e-3), (math.nan, 0.0), (0.0, math.inf), (True, 0.0), (0.0, False)]
)
def test_a_bias_bound_that_cannot_exist_is_rejected(bias):
    with pytest.raises(ValueError):
        PositionUncertainty.from_covariance(1e-4, 0.0, 1e-4, *bias)


def test_the_reach_along_a_direction_adds_the_bias_projection_to_the_random_spread():
    uncertainty = PositionUncertainty.from_covariance(0.01**2, 0.0, 0.01**2, 0.015, 0.004)

    assert uncertainty.reach_along(Vec2(1.0, 0.0), 3.0) == pytest.approx(0.015 + 0.03)
    assert uncertainty.reach_along(Vec2(-1.0, 0.0), 3.0) == pytest.approx(0.015 + 0.03)
    assert uncertainty.reach_along(Vec2(0.0, 2.0), 3.0) == pytest.approx(0.004 + 0.03)
    assert uncertainty.reach_along(Vec2(1.0, 1.0), 3.0) == pytest.approx((0.015 + 0.004) / math.sqrt(2.0) + 0.03)


def test_without_bias_the_reach_is_the_random_spread_times_its_factor():
    uncertainty = PositionUncertainty.unbiased(0.02**2, 0.0, 0.01**2)

    assert uncertainty.reach_along(Vec2(1.0, 0.0), 3.0) == pytest.approx(3.0 * 0.02)
    assert uncertainty.reach_along(Vec2(0.0, 1.0), 6.0) == pytest.approx(6.0 * 0.01)
