import pytest

from payload.domain.motion.geometry import Vec2
from payload.domain.motion.planner import DockingGeometry, PlanningError, plan_dock, plan_park
from payload.domain.motion.zone import SafeZone

GEOMETRY = DockingGeometry()
WAITING = Vec2(-0.70, 0.50)


def _zone(plane_x: float) -> SafeZone:
    return SafeZone.square_from_plane_pose(plane_x, 0.0, 0.0, 0.8153)


@pytest.mark.parametrize("plane_x", [1.0, 0.95])
def test_rear_axis_must_keep_the_margin_even_when_the_gate_is_clear(plane_x):
    zone = _zone(plane_x)
    assert zone.clearance_m(GEOMETRY.pickup) < GEOMETRY.edge_margin_m < zone.clearance_m(GEOMETRY.gate)

    with pytest.raises(PlanningError) as entry:
        plan_dock(WAITING, GEOMETRY, zone)
    assert entry.value.code == "rear_entry_outside_safe_zone"

    with pytest.raises(PlanningError) as exit_error:
        plan_park(GEOMETRY.pickup, WAITING, GEOMETRY, zone)
    assert exit_error.value.code == "rear_exit_outside_safe_zone"


def test_exit_checks_the_actual_release_point_even_when_the_pickup_is_clear():
    zone = _zone(0.90)
    release = Vec2(-0.10, 0.0)
    assert zone.clearance_m(release) < GEOMETRY.edge_margin_m < zone.clearance_m(GEOMETRY.pickup)

    with pytest.raises(PlanningError) as error:
        plan_park(release, WAITING, GEOMETRY, zone)
    assert error.value.code == "rear_exit_outside_safe_zone"


def test_explicit_margin_applies_to_both_directions_at_the_zone_boundary():
    zone = _zone(0.9523)
    assert zone.clearance_m(GEOMETRY.pickup) == pytest.approx(0.0)

    plan_dock(WAITING, GEOMETRY, zone, edge_margin_m=0.0)
    plan_park(GEOMETRY.pickup, WAITING, GEOMETRY, zone, edge_margin_m=0.0)


@pytest.mark.parametrize("start", [Vec2(-0.030, 0.5585), Vec2(-0.033, 0.5599985)])
def test_return_segment_cannot_cross_the_disc_between_clear_endpoints(start):
    # The second crossing falls entirely between successive 5 mm samples.
    assert GEOMETRY.disc.clearance_m(start) > 0.0
    assert GEOMETRY.disc.clearance_m(Vec2(-0.122, start.y)) > 0.0

    with pytest.raises(PlanningError) as error:
        plan_dock(start, GEOMETRY, _zone(0.8853))
    assert error.value.code == "return_leg_inside_keep_out"


def test_tangent_return_leg_is_allowed():
    plan = plan_dock(Vec2(-0.030, 0.56), GEOMETRY, _zone(0.8853))

    assert plan.to_gate.return_leg_m == pytest.approx(0.092)
