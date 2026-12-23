from __future__ import annotations

import math
from dataclasses import dataclass

from payload.domain.motion.geometry import Vec2, require_finite


@dataclass(frozen=True, slots=True)
class PositionUncertainty:
    """
    Error of a planar position estimate, in the same frame as the position.

    The covariance (m^2) is the random part of the error, one standard deviation per sqrt(m^2).
    The bias bounds (m, per axis) are a separate, systematic part: the true position is believed to be
    within that distance of the estimate along each axis, whatever the noise. They are kept apart from
    the covariance because a bias does not average out and must not be hidden in the spread: a motion
    rule that reads only the spread would accept a bias that eventually pushes the payload off its path.
    """

    var_xx: float
    cov_xy: float
    var_yy: float
    bias_x_m: float
    bias_y_m: float

    def __post_init__(self) -> None:
        require_finite(var_xx=self.var_xx, cov_xy=self.cov_xy, var_yy=self.var_yy)
        require_finite(bias_x_m=self.bias_x_m, bias_y_m=self.bias_y_m)
        if self.bias_x_m < 0.0 or self.bias_y_m < 0.0:
            raise ValueError("bias bounds must not be negative")
        if self.var_xx < 0.0 or self.var_yy < 0.0:
            raise ValueError("variances must not be negative")
        if self.cov_xy * self.cov_xy > self.var_xx * self.var_yy * (1.0 + 1e-9):
            raise ValueError("covariance matrix must be positive semi-definite")

    @classmethod
    def unbiased(cls, var_xx: float, cov_xy: float, var_yy: float) -> PositionUncertainty:
        return cls(var_xx, cov_xy, var_yy, 0.0, 0.0)

    @classmethod
    def unbiased_isotropic(cls, std_m: float) -> PositionUncertainty:
        """Same spread in every direction and no systematic error, for one standard deviation in meters."""
        require_finite(std_m=std_m)
        if std_m < 0.0:
            raise ValueError("std_m must not be negative")
        return cls(std_m * std_m, 0.0, std_m * std_m, 0.0, 0.0)

    @classmethod
    def from_covariance(
        cls, var_xx: float, cov_xy: float, var_yy: float, bias_x_m: float, bias_y_m: float
    ) -> PositionUncertainty:
        return cls(var_xx, cov_xy, var_yy, bias_x_m, bias_y_m)

    def std_along(self, direction: Vec2) -> float:
        """Standard deviation of the position error projected on a direction, in meters."""
        unit = direction.normalized()
        variance = unit.x * unit.x * self.var_xx + 2.0 * unit.x * unit.y * self.cov_xy + unit.y * unit.y * self.var_yy
        return math.sqrt(max(0.0, variance))

    def reach_along(self, direction: Vec2, sigma_factor: float) -> float:
        """
        How far the true position can be from the estimate along a direction, in meters.

        The bias bound is a hard limit when the source guarantees it, and its projection is exact for a
        box of bounds on x and y. The random part is `sigma_factor` standard deviations, which is a
        statistical margin (about 99.7 % of the samples at 3, if the error is Gaussian), not a guarantee.
        """
        unit = direction.normalized()
        bias_m = abs(unit.x) * self.bias_x_m + abs(unit.y) * self.bias_y_m
        return bias_m + sigma_factor * self.std_along(direction)

    def worst_std(self) -> float:
        """Largest standard deviation over all directions, in meters."""
        mean = (self.var_xx + self.var_yy) / 2.0
        radius = math.hypot((self.var_xx - self.var_yy) / 2.0, self.cov_xy)
        return math.sqrt(max(0.0, mean + radius))
