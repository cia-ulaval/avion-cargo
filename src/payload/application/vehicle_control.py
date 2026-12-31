"""Operations exposed to the payload state machine. All points are in the aircraft frame (m)."""

from __future__ import annotations

from dataclasses import dataclass
from typing import Protocol

from payload.domain.motion.geometry import Vec2
from shared.contracts.messages import FailureReason


@dataclass(frozen=True, slots=True)
class MotionResult:
    position: Vec2 | None = None
    failure: FailureReason | None = None

    @property
    def success(self) -> bool:
        return self.failure is None

    @classmethod
    def failed(cls, code: str, message: str) -> MotionResult:
        return cls(failure=FailureReason(code, message))


class VehicleController(Protocol):
    """Each call completes at rest. Only one operation may own the wheels at a time."""

    async def move_to(self, target: Vec2) -> MotionResult:
        """Transit outside the aircraft exclusion disc."""
        ...

    async def approach_gate(self) -> MotionResult:
        """Stop, aligned, at the rear gate. Wait there for the caller to authorize entry."""
        ...

    async def enter_plane(self) -> MotionResult:
        """Authorize the second leg after approach_gate. Only latch contact confirms docking."""
        ...

    async def park(self, target: Vec2) -> MotionResult:
        """Leave the release point under the aircraft and move to the target."""
        ...

    async def stop(self) -> None:
        """Interrupt a move and invalidate any pending gate entry."""
        ...
