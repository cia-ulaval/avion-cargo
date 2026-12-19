from __future__ import annotations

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
    covariance: Covariance6
    quality: Quality


class StateEstimateSource(Protocol):
    def latest_state(self) -> PayloadPlanarStateEstimate | None: ...
