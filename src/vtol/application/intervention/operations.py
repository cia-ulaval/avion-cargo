from collections.abc import Callable
from dataclasses import dataclass

from vtol.domain.mission.intervention import Operation


@dataclass(frozen=True, slots=True)
class SimulatedOperation:
    """Only for the opt-in DLZ exercise. The physical sensor is not integrated."""

    operation: Operation

    def identify(self, payload_id: str | None) -> Operation:
        return self.operation


@dataclass(frozen=True, slots=True)
class PayloadEvidence:
    """Values must be for the expected payload. Missing evidence is explicitly unknown."""

    present: bool | None
    locked: bool | None
    identified_at_dlz: bool | None

    def operation(self) -> Operation:
        if self.present is True and self.locked is True and self.identified_at_dlz is False:
            return Operation.DEPOSIT
        if self.present is False and self.locked is False and self.identified_at_dlz is True:
            return Operation.RECOVERY
        return Operation.UNKNOWN


@dataclass(frozen=True, slots=True)
class ObservedOperation:
    """Ask for one coherent set of observations per visit, specific to the expected payload."""

    read: Callable[[str], PayloadEvidence]

    def identify(self, payload_id: str | None) -> Operation:
        return self.read(payload_id).operation() if payload_id else Operation.UNKNOWN
