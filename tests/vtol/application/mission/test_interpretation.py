from dataclasses import replace
from pathlib import Path

import pytest

from vtol.application.mission.interpretation import MissionInterpreter
from vtol.domain.mission.plan import DlzRoute, FlightPlan, LegKind, PlanItem

interpreter = MissionInterpreter(27.9780703, -82.0250184, 5)


@pytest.mark.parametrize("path", sorted(Path("simulation/missions").glob("paradise_advanced*.waypoints")))
def test_plan_identification_is_independent_of_waypoint_numbers(path):
    kinds = {22: LegKind.TAKEOFF, 17: LegKind.HOLD, 84: LegKind.VTOL_TAKEOFF}
    items = tuple(
        PlanItem(int(r[0]), kinds.get(int(r[3]), LegKind.OTHER), float(r[8]), float(r[9]))
        for r in (row.split() for row in path.read_text().splitlines()[1:])
    )
    assert interpreter.resolve(FlightPlan("first", items)) == DlzRoute("first", 15, 16, 17, 1)
    shifted = items[:5] + (replace(items[4], seq=5),) + tuple(replace(item, seq=item.seq + 1) for item in items[5:])
    assert interpreter.resolve(FlightPlan("new", shifted)) == DlzRoute("new", 16, 17, 18, 1)


def test_invalid_or_ambiguous_plans_do_not_authorize_a_departure():
    hold = PlanItem(4, LegKind.HOLD, 27.9780703, -82.0250184)
    takeoff = PlanItem(5, LegKind.VTOL_TAKEOFF, 0, 0)
    for items in [
        (),
        (hold,),
        (takeoff,),
        (hold, takeoff, hold),
        (replace(hold, latitude_deg=10), takeoff),
        (hold, replace(takeoff, kind=LegKind.OTHER), takeoff),
    ]:
        assert interpreter.resolve(FlightPlan("bad", items)) is None
