"""Identity, ground deadlines and recovery policy, independent of storage technology."""

import time
from collections.abc import Callable
from dataclasses import replace
from uuid import uuid4

from vtol.application.intervention.ports import InterventionRepository, OperationSource
from vtol.domain.mission.intervention import Intervention, Operation, Phase, TransferStatus


class InterventionManager:
    def __init__(
        self,
        repository: InterventionRepository,
        operations: OperationSource,
        payload_id: str | None,
        clock: Callable[[], float] = time.time,
    ):
        self._repository = repository
        self._operations = operations
        self._payload_id = payload_id
        self._clock = clock
        self.current = repository.latest()
        self._deadline: float | None = None

    @property
    def payload_id(self) -> str | None:
        return self._payload_id

    @property
    def available(self) -> bool:
        return self.current is None or self.current.next_sortie_observed

    def _save(self, record: Intervention) -> None:
        self._repository.save(record)
        self.current = record

    def update(self, **changes) -> None:
        assert self.current is not None
        self._save(replace(self.current, version=self.current.version + 1, **changes))

    def new_sortie(self) -> None:
        """Only a separately observed return to base or initial takeoff clears the previous visit."""
        if not self.available:
            end = Phase.COMPLETED if self.current.phase is Phase.COMPLETED else Phase.INTERRUPTED
            self.update(phase=end, next_sortie_observed=True)
            self._deadline = None

    def begin(self, revision: str) -> Intervention:
        if not self.available:
            raise RuntimeError("A new sortie has not been established")
        operation = self._operations.identify(self._payload_id)
        record = Intervention(uuid4().hex, revision, self._payload_id, operation, self._clock())
        self._save(record)
        return record

    def touchdown(self, now_s: float, timeout_s: float) -> None:
        if self.current.phase is not Phase.PRECISION_LANDING:
            raise RuntimeError("Touchdown already recorded")
        self.update(phase=Phase.PAYLOAD_TRANSFER, deadline_s=self._clock() + timeout_s)
        self._deadline = now_s + timeout_s

    def deadline(self, now_s: float, timeout_s: float) -> float:
        """Use monotonic time while running and only restore wall time across a restart."""
        if self._deadline is None:
            if self.current is None or self.current.deadline_s is None:
                raise RuntimeError("No ground deadline on record")
            remaining = self.current.deadline_s - self._clock()
            if remaining > timeout_s:
                raise RuntimeError("Inconsistent clock after restart")
            self._deadline = now_s + remaining
        return self._deadline

    def reserve_transfer(self) -> str:
        record = self.current
        if (
            record is None
            or record.phase is not Phase.PAYLOAD_TRANSFER
            or record.command_id
            or record.operation is Operation.UNKNOWN
            or record.transfer is not TransferStatus.PENDING
        ):
            raise RuntimeError("Cannot issue a second or unidentified transfer")
        command_id = uuid4().hex
        self.update(command_id=command_id, transfer=TransferStatus.REQUESTED)
        return command_id
