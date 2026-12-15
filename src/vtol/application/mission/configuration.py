from dataclasses import dataclass
from math import isfinite


@dataclass(frozen=True, slots=True)
class MissionConfiguration:
    landing_mode_hold_s: float = 5.0
    mode_change_timeout_s: float = 5.0
    landed_status_timeout_s: float = 2.0
    precision_landing_item_seq: int | None = None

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
