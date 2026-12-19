"""Landing assistance when the flight controller owns the rest of the sortie."""

from dataclasses import dataclass
from enum import Enum, auto

from vtol.application.intervention.contracts import (
    Action,
    Decision,
    DispatchStatus,
    Feedback,
    FlightCondition,
    Transition,
)


class AssistancePhase(Enum):
    IDLE = auto()
    PLANE_TAKEOFF = auto()
    LANDING_ACTIVATION = auto()
    VTOL_LAND = auto()
    PAYLOAD_TRANSFER = auto()
    VTOL_TAKEOFF = auto()
    RETURN_HOME = auto()


@dataclass(frozen=True, slots=True)
class AssistanceObservation:
    now_s: float
    condition: FlightCondition = FlightCondition.UNAVAILABLE
    initial_takeoff: bool = False
    takeoff_complete: bool = False
    planned_landing: bool = False
    can_assist: bool = False
    airborne: bool = False
    hover_since_s: float | None = None
    continuity_limit_s: float = 0.0
    touchdown_s: float | None = None
    departure_started: bool = False
    returning: bool = False
    sortie_complete: bool = False
    feedback: Feedback | None = None

    @property
    def descending(self) -> bool:
        return self.condition is FlightCondition.DESCENDING or self.planned_landing


def _transition(target: AssistancePhase, description: str) -> Decision[AssistancePhase]:
    # Recheck the descent on the first tick of VTOL_LAND before opening the camera.
    return Decision(description=description, vision_required=False, effect=Transition(target))


def _wait(description: str, *, vision: bool = False) -> Decision[AssistancePhase]:
    return Decision(description=description, vision_required=vision)


@dataclass(frozen=True, slots=True)
class HoverMemory:
    since_s: float
    last_tick_s: float


def idle(
    obs: AssistanceObservation, previous: HoverMemory | None, hold_s: float, observe_takeoff: bool
) -> tuple[Decision[AssistancePhase], HoverMemory | None]:
    if observe_takeoff and obs.initial_takeoff:
        return _transition(AssistancePhase.PLANE_TAKEOFF, "Observing the FC's fixed-wing takeoff."), None
    if obs.descending and obs.can_assist:
        return _transition(AssistancePhase.VTOL_LAND, "FC landing phase confirmed."), None

    memory = None
    if obs.condition is FlightCondition.HOVERING and obs.airborne:
        since = obs.now_s
        if previous and 0 <= obs.now_s - previous.last_tick_s < obs.continuity_limit_s:
            since = previous.since_s
            if obs.hover_since_s is not None:
                # A brief exit between observations also restarts the dwell.
                since = max(since, obs.hover_since_s)
        if obs.now_s - since >= hold_s:
            return _transition(AssistancePhase.LANDING_ACTIVATION, "Continuous hover confirmed."), None
        memory = HoverMemory(since, obs.now_s)
    return _wait("Waiting for the next mission cycle."), memory


def plane_takeoff(obs: AssistanceObservation) -> Decision[AssistancePhase]:
    if obs.condition is FlightCondition.HOVERING or obs.descending:
        return _transition(AssistancePhase.IDLE, "FC entered the landing approach.")
    if obs.takeoff_complete:
        return _transition(AssistancePhase.IDLE, "Fixed-wing takeoff complete.")
    return _wait("Observing the plane takeoff phase.")


def activate(obs: AssistanceObservation, qualified_at_s: float | None, timeout_s: float) -> Decision[AssistancePhase]:
    if obs.condition is FlightCondition.DESCENDING and obs.can_assist:
        return _transition(AssistancePhase.VTOL_LAND, "Landing confirmed by the flight controller.")
    if obs.condition is not FlightCondition.HOVERING or not obs.airborne:
        return _transition(AssistancePhase.IDLE, "Landing activation interrupted by flight-controller status.")
    if qualified_at_s is None or (obs.hover_since_s is not None and obs.hover_since_s > qualified_at_s):
        return _transition(AssistancePhase.IDLE, "Hover was interrupted after the dwell check.")

    feedback = obs.feedback
    if feedback is None:
        return Decision(description="Requesting landing.", vision_required=False, effect=Action.REQUEST_LANDING)
    if feedback.status is DispatchStatus.NOT_SENT:
        return _transition(AssistancePhase.IDLE, "Flight conditions changed before the landing request.")
    if feedback.status in (DispatchStatus.REJECTED, DispatchStatus.UNKNOWN):
        return Decision(description=feedback.error or "Landing request failed.", vision_required=False, failed=True)
    if obs.now_s - feedback.requested_at_s >= timeout_s:
        return Decision(
            description="Flight controller did not confirm landing in time.", vision_required=False, failed=True
        )
    return _wait("Waiting for the flight controller to confirm landing.")


def land(obs: AssistanceObservation, entered_s: float, vision_active: bool) -> Decision[AssistancePhase]:
    if obs.touchdown_s is not None and obs.touchdown_s >= entered_s:
        return _transition(AssistancePhase.PAYLOAD_TRANSFER, "Touchdown confirmed by the flight controller.")
    if not obs.descending:
        return _transition(AssistancePhase.IDLE, "Precision landing interrupted by flight-controller status.")
    if not obs.can_assist:
        # Keep an existing session open without publishing until touchdown is confirmed.
        return _wait("Waiting for a fresh touchdown confirmation.", vision=vision_active)
    return _wait("Publishing precision landing targets during the FC's VTOL landing.", vision=True)


def payload_transfer(obs: AssistanceObservation) -> Decision[AssistancePhase]:
    if obs.departure_started:
        return _transition(AssistancePhase.VTOL_TAKEOFF, "FC started the VTOL takeoff after the payload stop.")
    return _wait("Payload drop is not implemented in this profile. Waiting for the FC to resume the mission.")


def vtol_takeoff(obs: AssistanceObservation) -> Decision[AssistancePhase]:
    if obs.returning:
        return _transition(AssistancePhase.RETURN_HOME, "FC transitioned to fixed-wing return flight.")
    return _wait("Observing the VTOL takeoff phase.")


def return_home(obs: AssistanceObservation) -> Decision[AssistancePhase]:
    if obs.sortie_complete:
        return _transition(AssistancePhase.IDLE, "Return complete. Aircraft landed and disarmed.")
    return _wait("FC is executing the fixed-wing return home.")
