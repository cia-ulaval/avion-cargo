from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Literal, Protocol

Quality = Literal["good", "degraded", "poor", "unknown"]
Vector6 = tuple[float, float, float, float, float, float]
Covariance6 = tuple[Vector6, Vector6, Vector6, Vector6, Vector6, Vector6]


@dataclass(frozen=True, slots=True)
class PayloadPlanarStateEstimate:
    sequence: int
    published_at_monotonic_ns: int
    frame_id: Literal["vtol_gravity_aligned_frame"]
    reference_point: Literal["payload_chassis_origin"]

    x_m: float
    y_m: float
    vx_m_s: float
    vy_m_s: float
    yaw_rad: float
    yaw_rate_rad_s: float

    # Covariance for [x, y, vx, vy, yaw, yaw_rate], in that exact order.
    # It represents random error only; systematic bias is reported separately.
    covariance: Covariance6
    # Absolute bounds on systematic bias, in the same frame and units as the state.
    position_bias_bound_m: tuple[float, float]
    yaw_bias_bound_rad: float
    quality: Quality

    def __post_init__(self) -> None:
        if not isinstance(self.position_bias_bound_m, tuple) or len(self.position_bias_bound_m) != 2:
            raise ValueError("position_bias_bound_m must contain x and y bounds")
        bounds = (*self.position_bias_bound_m, self.yaw_bias_bound_rad)
        if any(
            isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value < 0.0
            for value in bounds
        ):
            raise ValueError("bias bounds must be finite and non-negative")


class StateEstimateSource(Protocol):
    def latest_state(self) -> PayloadPlanarStateEstimate | None: ...
