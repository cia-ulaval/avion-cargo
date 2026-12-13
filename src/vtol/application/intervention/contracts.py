"""Immutable observations and decisions exchanged on one tick of the companion."""

from dataclasses import dataclass
from enum import Enum, auto
from typing import Generic, TypeVar

from vtol.domain.mission.intervention import TransferStatus

PhaseT = TypeVar("PhaseT", bound=Enum)


class FlightCondition(Enum):
    UNAVAILABLE = auto()
    NAVIGATING = auto()
    HOVERING = auto()
    DESCENDING = auto()
    EXTERNAL_CONTROL = auto()


class DispatchStatus(Enum):
    NOT_SENT = auto()
    SENT = auto()
    REJECTED = auto()
    UNKNOWN = auto()
    PENDING = auto()


class Departure(Enum):
    WAITING = auto()
    RUNNING = auto()
    CONFIRMED = auto()
    INTERRUPTED = auto()


class Action(Enum):
    REQUEST_PRECISION_HOVER = auto()
    REQUEST_LANDING = auto()
    START_TRANSFER = auto()
    RESUME_MISSION = auto()


@dataclass(frozen=True, slots=True)
class Feedback:
    action: Action
    status: DispatchStatus
    requested_at_s: float
    source: FlightCondition = FlightCondition.UNAVAILABLE
    action_id: str | None = None
    error: str | None = None


@dataclass(frozen=True, slots=True)
class Observation:
    now_s: float
    condition: FlightCondition = FlightCondition.UNAVAILABLE
    prepare_vision: bool = False
    authorized: bool = False
    at_hold: bool = False
    in_position: bool = False
    airborne: bool = False
    touchdown: bool = False
    transfer_ready: bool = False
    departure_ready: bool = False
    departure: Departure = Departure.WAITING
    acquisition_s: float | None = None
    measurement_s: float | None = None
    horizontal_error_m: float | None = None
    ground_speed_mps: float | None = None
    vertical_speed_mps: float | None = None
    altitude_m: float | None = None
    feedback: Feedback | None = None
    transfer: TransferStatus = TransferStatus.PENDING
    deadline_elapsed: bool = False
    interrupted: bool = False


@dataclass(frozen=True, slots=True)
class Transition(Generic[PhaseT]):
    target: PhaseT


@dataclass(frozen=True, slots=True, kw_only=True)
class Decision(Generic[PhaseT]):
    description: str
    vision_required: bool
    effect: Action | Transition[PhaseT] | None = None
    failed: bool = False
