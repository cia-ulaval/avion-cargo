from itertools import pairwise

import pytest

from payload.domain.motion.geometry import Vec2
from payload.domain.motion.planner import DockingGeometry, PlanningError, plan_around_disc, plan_dock, plan_park
from payload.domain.motion.zone import HalfPlane, SafeZone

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


@pytest.mark.parametrize("side", [-1, 1])
def test_both_directions_can_detour_when_another_payload_blocks_the_direct_line(side):
    zone = _zone(0.2)
    waiting = Vec2(-0.75, side * 0.75)
    other = Vec2(-0.96, side * 0.38)
    direct = plan_around_disc(waiting, GEOMETRY.arc_end, GEOMETRY.disc, zone)
    assert direct.length_m == pytest.approx(waiting.distance_to(GEOMETRY.arc_end))
    assert direct.point_at(direct.length_m / 2).distance_to(other) < GEOMETRY.payload_separation_m

    dock = plan_dock(waiting, GEOMETRY, zone, other_payload=other)
    park = plan_park(GEOMETRY.pickup, waiting, GEOMETRY, zone, other_payload=other)

    for path in (dock.to_gate.path, dock.entry.path, park.path):
        assert min(p.distance_to(other) for p in path.points) >= GEOMETRY.payload_separation_m
        assert min(zone.clearance_m(p) for p in path.points) >= GEOMETRY.edge_margin_m


def test_blocked_line_is_refused_if_neither_arc_fits_the_zone():
    zone = SafeZone((HalfPlane(Vec2(1.0, 0.0), -0.58),))
    with pytest.raises(PlanningError) as error:
        plan_around_disc(
            Vec2(-0.75, 0.75),
            GEOMETRY.arc_end,
            GEOMETRY.disc,
            zone,
            GEOMETRY.edge_margin_m,
            other_payload=Vec2(-0.96, 0.38),
            separation_m=GEOMETRY.payload_separation_m,
        )
    assert error.value.code == "other_payload_in_the_way"


def test_transit_chords_stay_out_of_the_disc_between_samples():
    path = plan_around_disc(Vec2(0.65, 0.0), GEOMETRY.arc_end, GEOMETRY.disc)
    midpoints = ((a + b) * 0.5 for a, b in pairwise(path.points))
    assert min(GEOMETRY.disc.clearance_m(p) for p in midpoints) >= -1e-6


def test_other_payload_separation_also_applies_between_axis_samples():
    # The closest point on the entry lies between two samples, both of which are clear.
    other = Vec2(-0.5735, GEOMETRY.payload_separation_m - 4e-6)
    with pytest.raises(PlanningError) as error:
        plan_dock(Vec2(0.55, -0.60), GEOMETRY, other_payload=other)
    assert error.value.code == "other_payload_in_the_way"


def test_the_rear_axis_alone_is_a_complete_path_when_no_transit_is_needed():
    dock = plan_dock(GEOMETRY.arc_end, GEOMETRY)
    park = plan_park(GEOMETRY.pickup, GEOMETRY.arc_end, GEOMETRY)

    assert dock.to_gate.path.length_m == pytest.approx(GEOMETRY.gate.distance_to(GEOMETRY.arc_end))
    assert park.path.length_m == pytest.approx(GEOMETRY.pickup.distance_to(GEOMETRY.arc_end))
    with pytest.raises(PlanningError) as error:
        plan_park(GEOMETRY.arc_end, GEOMETRY.arc_end, GEOMETRY)
    assert error.value.code == "start_equals_goal"
