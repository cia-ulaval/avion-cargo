from dataclasses import dataclass
from math import isfinite

from vtol.domain.drone import HoldPosition


@dataclass(frozen=True, slots=True)
class DlzDeliveryConfiguration:
    """Opt-in delivery exercise with a simulated payload confirmation."""

    latitude_deg: float
    longitude_deg: float
    ground_timeout_s: float
    simulated_confirmation_s: float | None = 10.0
    payload_id: str | None = None
    precision_loiter_radius_m: float = 3.0
    vision_entry_m: float = 30.0
    vision_exit_m: float = 40.0
    plan_tolerance_m: float = 5.0
    simulated_operation: str = "unknown"
    parking_target_m: tuple[float, float, float] | None = None  # (x, y, z) in the plane frame

    def __post_init__(self) -> None:
        HoldPosition(self.latitude_deg, self.longitude_deg, 0.0)
        timeout = self.ground_timeout_s
        if isinstance(timeout, bool) or not isfinite(timeout) or timeout <= 0:
            raise ValueError("ground_timeout_s must be finite and positive")
        delay = self.simulated_confirmation_s
        if delay is not None and (isinstance(delay, bool) or not isfinite(delay) or delay <= 0):
            raise ValueError("simulated_confirmation_s must be positive or null")
        if self.payload_id is not None and (not isinstance(self.payload_id, str) or not self.payload_id.strip()):
            raise ValueError("DLZ payload_id must be a non-empty string or null")
        radius = self.precision_loiter_radius_m
        if isinstance(radius, bool) or not isinstance(radius, (int, float)) or not isfinite(radius) or radius <= 0:
            raise ValueError("precision_loiter_radius_m must be finite and positive")
        for name in ("vision_entry_m", "vision_exit_m", "plan_tolerance_m"):
            distance = getattr(self, name)
            if (
                isinstance(distance, bool)
                or not isinstance(distance, (float, int))
                or not isfinite(distance)
                or distance <= 0
            ):
                raise ValueError(f"{name} must be finite and positive")
        if self.vision_exit_m <= self.vision_entry_m:
            raise ValueError("vision_exit_m must be larger than vision_entry_m")
        if self.simulated_operation not in ("deposit", "recovery", "unknown"):
            raise ValueError("simulated_operation must be deposit, recovery or unknown")
        target = self.parking_target_m
        if target is not None:
            if (
                not isinstance(target, (list, tuple))
                or len(target) != 3
                or any(isinstance(v, bool) or not isinstance(v, (int, float)) or not isfinite(v) for v in target)
                or target[2] != 0
            ):
                raise ValueError("parking_target_m must contain three finite plane-local coordinates with z = 0")
            object.__setattr__(self, "parking_target_m", tuple(target))


@dataclass(frozen=True, slots=True)
class MissionConfiguration:
    landing_mode_hold_s: float = 5.0
    mode_change_timeout_s: float = 5.0
    landed_status_timeout_s: float = 2.0
    precision_landing_item_seq: int | None = None
    dlz_delivery: DlzDeliveryConfiguration | None = None

    def __post_init__(self) -> None:
        for name in (
            "landing_mode_hold_s",
            "mode_change_timeout_s",
            "landed_status_timeout_s",
        ):
            value = getattr(self, name)
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not isfinite(value) or value <= 0:
                raise ValueError(f"{name} must be finite and positive")
        seq = self.precision_landing_item_seq
        if seq is not None and (isinstance(seq, bool) or not isinstance(seq, int) or not 0 <= seq <= 65535):
            raise ValueError("precision_landing_item_seq must be an integer in 0..65535 or null")
