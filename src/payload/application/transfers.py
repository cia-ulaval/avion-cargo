"""Payload transfer port. Acceptance and physical completion are separate events."""

from collections.abc import Awaitable, Callable
from dataclasses import dataclass
from typing import Protocol

from shared.contracts.messages import CommandReceipt, DockRequest, PayloadOperationEvent, UndockRequest


@dataclass(frozen=True, slots=True)
class Transfer:
    receipt: CommandReceipt
    result: Callable[[], Awaitable[PayloadOperationEvent]] | None = None


class TransferPort(Protocol):
    async def reserve(self, command: DockRequest | UndockRequest) -> Transfer:
        """Reserve once by command id. An identical request must refer to the same operation."""
        ...
