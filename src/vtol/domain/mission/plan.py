"""Flight-plan vocabulary shared by plan sources and route interpreters."""

from dataclasses import dataclass
from enum import Enum, auto


class LegKind(Enum):
    HOLD = auto()
    VTOL_TAKEOFF = auto()
    TAKEOFF = auto()
    OTHER = auto()


@dataclass(frozen=True, slots=True)
class PlanItem:
    seq: int
    kind: LegKind
    latitude_deg: float
    longitude_deg: float


@dataclass(frozen=True, slots=True)
class FlightPlan:
    revision: str
    items: tuple[PlanItem, ...]


@dataclass(frozen=True, slots=True)
class DlzRoute:
    revision: str
    hold: int
    departure: int
    following: int | None
    initial_takeoff: int | None
