"""Synchronous decision rules. No I/O, protocol values, mutable services or clock reads."""

from dataclasses import dataclass

from vtol.application.intervention.contracts import (
    Action,
    Decision,
    Departure,
    DispatchStatus,
    FlightCondition,
    Observation,
    Transition,
)
from vtol.domain.mission.intervention import Phase, TransferStatus


@dataclass(frozen=True, slots=True)
class ApproachMemory:
    entered_s: float
    centered_since_s: float | None = None
    last_measurement_s: float | None = None


def wait(description: str, vision: bool = False) -> Decision[Phase]:
    return Decision(description=description, vision_required=vision)


def transition(phase: Phase, description: str) -> Decision[Phase]:
    return Decision(
        description=description,
        vision_required=phase is Phase.PRECISION_LANDING,
        effect=Transition(phase),
        failed=phase is Phase.INTERRUPTED,
    )


def request(action: Action, description: str) -> Decision[Phase]:
    return Decision(
        description=description,
        vision_required=action in (Action.REQUEST_PRECISION_HOVER, Action.REQUEST_LANDING),
        effect=action,
    )


def standby(obs: Observation) -> Decision[Phase]:
    if obs.authorized and obs.airborne and obs.at_hold and obs.condition is FlightCondition.NAVIGATING:
        return transition(Phase.PRECISION_LANDING, "DLZ intervention authorized.")
    return wait("Monitoring the flight.", obs.prepare_vision)


def _track(obs: Observation, previous: ApproachMemory) -> ApproachMemory:
    measured = obs.measurement_s
    last = previous.last_measurement_s
    if measured is None or not 0 <= obs.now_s - measured < 0.4 or measured < previous.entered_s:
        return ApproachMemory(previous.entered_s, None, last)
    centered = (
        obs.acquisition_s is not None
        and previous.entered_s <= obs.acquisition_s <= obs.now_s
        and obs.condition is FlightCondition.HOVERING
        and obs.ground_speed_mps is not None
        and 0 <= obs.ground_speed_mps < 0.5
        and obs.vertical_speed_mps is not None
        and abs(obs.vertical_speed_mps) < 0.35
        and obs.horizontal_error_m is not None
        and 0 <= obs.horizontal_error_m <= 0.65
    )
    since = previous.centered_since_s if last is not None and 0 <= measured - last < 0.4 else None
    if not centered:
        since = None
    elif since is None or since < obs.acquisition_s:
        since = max(measured, obs.acquisition_s)
    return ApproachMemory(previous.entered_s, since, measured)


def precision_landing(
    obs: Observation, previous: ApproachMemory, timeout_s: float
) -> tuple[Decision[Phase], ApproachMemory]:
    memory = _track(obs, previous)
    result = obs.feedback
    sent = result.action if result and result.status is DispatchStatus.SENT else None
    landing = sent is Action.REQUEST_LANDING
    hovering = sent is Action.REQUEST_PRECISION_HOVER

    if obs.interrupted or not obs.authorized or obs.condition is FlightCondition.EXTERNAL_CONTROL:
        return transition(Phase.INTERRUPTED, "DLZ control withdrawn."), memory
    if result and result.status in (DispatchStatus.REJECTED, DispatchStatus.UNKNOWN):
        return transition(Phase.INTERRUPTED, "Flight request rejected or outcome unknown."), memory
    reacquiring = hovering and result.source is FlightCondition.DESCENDING and previous.centered_since_s is None
    if obs.condition is FlightCondition.DESCENDING and not landing and not reacquiring:
        return transition(Phase.STANDBY, "External landing; visual assistance only."), memory
    if obs.touchdown:
        if landing and obs.condition is FlightCondition.DESCENDING:
            return transition(Phase.PAYLOAD_TRANSFER, "Touchdown confirmed."), memory
        return transition(Phase.INTERRUPTED, "Touchdown without a managed descent."), memory

    pending = (hovering and obs.condition is not FlightCondition.HOVERING) or (
        landing and obs.condition is not FlightCondition.DESCENDING
    )
    if pending:
        if obs.now_s - result.requested_at_s >= timeout_s:
            return transition(Phase.INTERRUPTED, "Flight change was not confirmed."), memory
        return wait("Waiting for the requested flight change.", True), memory
    if not obs.airborne or not obs.at_hold:
        return wait("Waiting for a fresh airborne observation at the DLZ.", True), memory
    if obs.condition is FlightCondition.NAVIGATING and obs.in_position:
        return request(Action.REQUEST_PRECISION_HOVER, "Requesting precision hover."), memory
    if obs.condition is FlightCondition.DESCENDING and landing:
        lost = (
            obs.acquisition_s is None
            or memory.last_measurement_s is None
            or obs.now_s - memory.last_measurement_s >= 1.5
        )
        if obs.altitude_m is not None and obs.altitude_m > 3 and lost:
            return request(Action.REQUEST_PRECISION_HOVER, "Reacquiring the target."), memory
    if (
        hovering
        and memory.centered_since_s is not None
        and memory.last_measurement_s - memory.centered_since_s >= 2
        # Crossing the marker while still drifting is insufficient for descent.
        and obs.ground_speed_mps < 0.2
    ):
        return request(Action.REQUEST_LANDING, "Target stable. Requesting landing."), memory
    return wait("Tracking the landing target.", True), memory


def payload_transfer(obs: Observation) -> Decision[Phase]:
    if obs.interrupted or not obs.authorized:
        return transition(Phase.INTERRUPTED, "Transfer interrupted.")
    if obs.transfer is TransferStatus.CONFIRMED:
        return transition(Phase.MISSION_RESUMPTION, "Transfer confirmed.")
    if obs.deadline_elapsed:
        # Existing DLZ simulation policy. A timeout never counts as a successful transfer.
        return transition(Phase.MISSION_RESUMPTION, "Transfer deadline elapsed without confirmation.")
    if obs.transfer_ready and obs.transfer is TransferStatus.PENDING:
        return request(Action.START_TRANSFER, "Requesting payload transfer.")
    return wait("Waiting for the payload.")


def resume(obs: Observation) -> Decision[Phase]:
    if obs.feedback and obs.feedback.status in (DispatchStatus.UNKNOWN, DispatchStatus.REJECTED):
        return transition(Phase.INTERRUPTED, "Departure request rejected or outcome unknown.")
    if obs.interrupted or not obs.authorized or obs.departure is Departure.INTERRUPTED:
        return transition(Phase.INTERRUPTED, "Mission resumption interrupted.")
    if obs.departure is Departure.CONFIRMED:
        return transition(Phase.STANDBY, "Departure confirmed. Navigation returned to FC.")
    if obs.departure is Departure.WAITING and obs.departure_ready:
        return request(Action.RESUME_MISSION, "Requesting mission resumption.")
    return wait("Waiting for the FC to resume navigation.")
