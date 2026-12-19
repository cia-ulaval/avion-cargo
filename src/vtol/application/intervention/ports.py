from typing import Protocol

from vtol.domain.mission.intervention import Intervention, Operation


class InterventionRepository(Protocol):
    def latest(self) -> Intervention | None: ...

    def save(self, intervention: Intervention) -> None:
        """Persist a new record or the next version, rejecting concurrent updates."""
        ...


class OperationSource(Protocol):
    def identify(self, payload_id: str | None) -> Operation:
        """Return UNKNOWN when the available evidence is insufficient or inconsistent."""
        ...
