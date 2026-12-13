"""Lifecycle adapter for the shared engine. The policy is evaluated exactly once per tick."""

from vtol.application.intervention import policy
from vtol.application.intervention.contracts import Decision, Observation, Transition
from vtol.domain.mission.intervention import Phase


class InterventionState:
    def __init__(self, phase: Phase, timeout_s: float):
        self.phase = phase
        self.name = phase.name.lower()
        self.timeout_s = timeout_s
        self._decision: Decision | None = None
        self._memory: policy.ApproachMemory | None = None

    async def start(self, input: Observation) -> None:
        self._memory = policy.ApproachMemory(input.now_s)

    async def exec(self, input: Observation) -> Decision:
        if self.phase is Phase.STANDBY:
            decision = policy.standby(input)
        elif self.phase is Phase.PRECISION_LANDING:
            decision, self._memory = policy.precision_landing(input, self._memory, self.timeout_s)
        elif self.phase is Phase.PAYLOAD_TRANSFER:
            decision = policy.payload_transfer(input)
        elif self.phase is Phase.MISSION_RESUMPTION:
            decision = policy.resume(input)
        else:
            decision = Decision(description="Intervention interrupted.", vision_required=False, failed=True)
        self._decision = decision
        return decision

    def next(self, input: Observation) -> "InterventionState":
        if self._decision and isinstance(self._decision.effect, Transition):
            return InterventionState(self._decision.effect.target, self.timeout_s)
        return self

    async def stop(self, input: Observation) -> None:
        self._memory = None

    def debug(self, input: Observation) -> None:
        pass
