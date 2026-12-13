"""Lifecycle adapter for the shared engine. The policy is evaluated exactly once per tick."""

from typing import assert_never

from vtol.application.intervention import assistance, policy
from vtol.application.intervention.assistance import AssistanceObservation, AssistancePhase
from vtol.application.intervention.contracts import Decision, Observation, Transition
from vtol.domain.mission.intervention import Phase


class AssistanceState:
    def __init__(
        self,
        hold_s: float,
        timeout_s: float,
        phase: AssistancePhase = AssistancePhase.IDLE,
        *,
        observe_takeoff: bool = True,
        qualified_at_s: float | None = None,
    ):
        self.phase = phase
        self.name = phase.name.lower()
        self._hold_s = hold_s
        self._timeout_s = timeout_s
        self._observe_takeoff = observe_takeoff
        self._qualified_at_s = qualified_at_s
        self._hover: assistance.HoverMemory | None = None
        self._decision: Decision[AssistancePhase] | None = None

    async def start(self, input: AssistanceObservation) -> None:
        self._entered_s = input.now_s

    async def exec(self, input: AssistanceObservation) -> Decision[AssistancePhase]:
        if self.phase is AssistancePhase.IDLE:
            decision, self._hover = assistance.idle(input, self._hover, self._hold_s, self._observe_takeoff)
        elif self.phase is AssistancePhase.PLANE_TAKEOFF:
            decision = assistance.plane_takeoff(input)
        elif self.phase is AssistancePhase.LANDING_ACTIVATION:
            decision = assistance.activate(input, self._qualified_at_s, self._timeout_s)
        elif self.phase is AssistancePhase.VTOL_LAND:
            active = self._decision is not None and self._decision.vision_required
            decision = assistance.land(input, self._entered_s, active)
        elif self.phase is AssistancePhase.PAYLOAD_TRANSFER:
            decision = assistance.payload_transfer(input)
        elif self.phase is AssistancePhase.VTOL_TAKEOFF:
            decision = assistance.vtol_takeoff(input)
        elif self.phase is AssistancePhase.RETURN_HOME:
            decision = assistance.return_home(input)
        else:
            assert_never(self.phase)
        self._decision = decision
        return decision

    def next(self, input: AssistanceObservation) -> "AssistanceState":
        if self._decision and isinstance(self._decision.effect, Transition):
            return AssistanceState(
                self._hold_s,
                self._timeout_s,
                self._decision.effect.target,
                observe_takeoff=self.phase is AssistancePhase.RETURN_HOME,
                qualified_at_s=input.now_s,
            )
        return self

    async def stop(self, input: AssistanceObservation) -> None:
        self._hover = self._decision = None

    def debug(self, input: AssistanceObservation) -> None:
        pass


class InterventionState:
    def __init__(self, phase: Phase, timeout_s: float):
        self.phase = phase
        self.name = phase.name.lower()
        self.timeout_s = timeout_s
        self._decision: Decision[Phase] | None = None
        self._memory: policy.ApproachMemory | None = None

    async def start(self, input: Observation) -> None:
        self._memory = policy.ApproachMemory(input.now_s)

    async def exec(self, input: Observation) -> Decision[Phase]:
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
