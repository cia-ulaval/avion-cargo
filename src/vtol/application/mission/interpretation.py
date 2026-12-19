"""Read-only plan interpretation. Neither protocol messages nor pilot commands here."""

import math
from typing import Protocol

from vtol.domain.mission.plan import DlzRoute, FlightPlan, LegKind


class RouteInterpreter(Protocol):
    def resolve(self, plan: FlightPlan) -> DlzRoute | None: ...


class MissionInterpreter:
    """Recognise one DLZ stop with an unambiguous continuation in the loaded plan."""

    def __init__(self, latitude_deg: float, longitude_deg: float, tolerance_m: float):
        self._latitude = latitude_deg
        self._longitude = longitude_deg
        self._tolerance = tolerance_m

    def _matches(self, latitude: float, longitude: float) -> bool:
        north = math.radians(latitude - self._latitude)
        east = math.radians((longitude - self._longitude + 180) % 360 - 180) * math.cos(math.radians(self._latitude))
        return math.hypot(north, east) * 6371000 <= self._tolerance

    def resolve(self, plan: FlightPlan) -> DlzRoute | None:
        items = plan.items
        matches = [
            i
            for i, item in enumerate(items)
            if item.kind is LegKind.HOLD and self._matches(item.latitude_deg, item.longitude_deg)
        ]
        if len(matches) != 1:
            return None
        index = matches[0]
        # Never skip an intervening instruction to reach a later takeoff.
        if index + 1 >= len(items) or items[index + 1].kind is not LegKind.VTOL_TAKEOFF:
            return None
        takeoffs = [item.seq for item in items[:index] if item.kind is LegKind.TAKEOFF]
        return DlzRoute(
            plan.revision,
            items[index].seq,
            items[index + 1].seq,
            items[index + 2].seq if index + 2 < len(items) else None,
            takeoffs[0] if len(takeoffs) == 1 else None,
        )
