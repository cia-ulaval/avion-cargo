from dataclasses import dataclass

from vtol.domain.mission.plan import FlightPlan


@dataclass(frozen=True, slots=True)
class MissionExecutionStatus:
    """
    Latest observed ArduPilot mission progress.
    """

    current_item_seq: int | None = None
    last_reached_item_seq: int | None = None
    last_updated_monotonic_s: float | None = None  # current item only
    mission_id: int | None = None
    last_reached_monotonic_s: float | None = None
    plan: FlightPlan | None = None

    def current_at(self, now_s: float, max_age_s: float) -> int | None:
        updated = self.last_updated_monotonic_s
        if updated is not None and 0 <= now_s - updated < max_age_s:
            return self.current_item_seq
        return None
