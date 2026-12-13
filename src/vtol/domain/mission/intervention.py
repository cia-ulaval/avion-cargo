"""Business data for one DLZ visit. All timestamps ending in _s here are UTC epoch seconds."""

from dataclasses import dataclass
from enum import Enum, auto


class Operation(Enum):
    DEPOSIT = auto()
    RECOVERY = auto()
    UNKNOWN = auto()


class TransferStatus(Enum):
    PENDING = auto()
    REQUESTED = auto()
    ACCEPTED = auto()
    CONFIRMED = auto()
    REJECTED = auto()
    ABORTED = auto()
    UNKNOWN = auto()
    TIMED_OUT = auto()


class Phase(Enum):
    STANDBY = auto()
    PRECISION_LANDING = auto()
    PAYLOAD_TRANSFER = auto()
    MISSION_RESUMPTION = auto()
    COMPLETED = auto()
    INTERRUPTED = auto()


@dataclass(frozen=True, slots=True)
class Intervention:
    intervention_id: str
    route_revision: str
    payload_id: str | None
    operation: Operation
    started_at_s: float
    phase: Phase = Phase.PRECISION_LANDING
    transfer: TransferStatus = TransferStatus.PENDING
    command_id: str | None = None
    deadline_s: float | None = None
    version: int = 0
    next_sortie_observed: bool = False
