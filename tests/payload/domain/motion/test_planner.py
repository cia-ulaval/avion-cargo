import math
import random

import pytest

from payload.domain.motion.geometry import Vec2
from payload.domain.motion.planner import (
    Disc,
    DockingGeometry,
    PlanningError,
    SafeZone,
    plan_around_disc,
    plan_dock,
    plan_park,
)
from payload.domain.motion.zone import HalfPlane

SAFE_HALF_SIDE_M = 0.8153
PLANE_CIRCLE_RADIUS_M = 0.3383
PAYLOAD_CIRCUMRADIUS_M = 0.1039


def _disc() -> Disc:
    return Disc(Vec2(0.0, 0.0), 0.56)


@pytest.mark.parametrize(
    ("start", "length_m"),
    [
        (Vec2(0.65, 0.0), 1.83),
        (Vec2(0.6, 0.5), 1.56),
        (Vec2(0.0, 0.75), 1.03),
        (Vec2(0.5, -0.7), 1.47),
        (Vec2(-0.5, 0.75), 0.76),
    ],
)
def test_transit_lengths_match_the_strategy_document(start, length_m):
    geometry = DockingGeometry()

    path = plan_around_disc(start, geometry.arc_end, geometry.disc)

    assert path.length_m == pytest.approx(length_m, abs=0.01)


def test_path_around_the_disc_has_the_length_of_tangent_arc_tangent():
    disc = _disc()
    distance = 1.5
    tangent_length = math.sqrt(distance**2 - disc.radius_m**2)
    arc_angle = math.pi - 2.0 * math.acos(disc.radius_m / distance)
    expected = 2.0 * tangent_length + disc.radius_m * arc_angle

    path = plan_around_disc(Vec2(distance, 0.0), Vec2(-distance, 0.0), disc)

    assert path.length_m == pytest.approx(expected, abs=1e-3)


def test_clear_line_of_sight_gives_a_straight_path():
    path = plan_around_disc(Vec2(1.0, 0.8), Vec2(-1.0, 0.9), _disc())

    assert path.length_m == pytest.approx(Vec2(1.0, 0.8).distance_to(Vec2(-1.0, 0.9)), abs=1e-6)


def test_path_never_enters_the_disc_wherever_it_starts():
    disc = _disc()
    goal = Vec2(-0.56, 0.0)
    rng = random.Random(3)
    for _ in range(200):
        angle = rng.uniform(-math.pi, math.pi)
        radius = rng.uniform(0.56, 1.1)
        start = Vec2(radius * math.cos(angle), radius * math.sin(angle))

        path = plan_around_disc(start, goal, disc)

        assert min(disc.clearance_m(point) for point in path.points) > -1e-6
        assert path.start.distance_to(start) < 1e-9
        assert path.end.distance_to(goal) < 1e-9


def test_safe_zone_edge_pushes_the_path_to_the_other_side_of_the_plane():
    disc = _disc()
    start, goal = Vec2(0.6, -0.2), Vec2(-0.56, 0.0)
    free = plan_around_disc(start, goal, disc)
    bounded_below = SafeZone((HalfPlane(Vec2(0.0, -1.0), 0.5),))

    constrained = plan_around_disc(start, goal, disc, bounded_below)

    assert min(point.y for point in free.points) < -0.5
    assert min(point.y for point in constrained.points) > -0.5
    assert constrained.length_m > free.length_m


def test_no_path_is_returned_when_the_safe_zone_leaves_no_way_around():
    narrow = SafeZone.square_from_plane_pose(0.0, 0.0, 0.0, 0.3)
    wide_enough_for_ends = SafeZone(narrow.half_planes[2:])

    with pytest.raises(PlanningError) as error:
        plan_around_disc(Vec2(0.6, 0.0), Vec2(-0.56, 0.0), _disc(), wide_enough_for_ends)

    assert error.value.code == "no_free_path"


def test_start_inside_the_disc_is_refused():
    with pytest.raises(PlanningError) as error:
        plan_around_disc(Vec2(0.1, 0.0), Vec2(-0.56, 0.0), _disc())

    assert error.value.code == "start_inside_keep_out"


def test_dlz_edge_is_fixed_in_the_dlz_frame_whatever_the_plane_pose():
    plane_x, plane_y, plane_yaw = 0.3, -0.2, 0.5
    zone = SafeZone.square_from_plane_pose(plane_x, plane_y, plane_yaw, SAFE_HALF_SIDE_M)

    for dlz_point, expected in (
        (Vec2(0.8, 0.1), SAFE_HALF_SIDE_M - 0.8),
        (Vec2(-0.2, -0.78), SAFE_HALF_SIDE_M - 0.78),
        (Vec2(0.0, 0.9), SAFE_HALF_SIDE_M - 0.9),
    ):
        in_plane_frame = (dlz_point - Vec2(plane_x, plane_y)).rotated(-plane_yaw)

        assert zone.clearance_m(in_plane_frame) == pytest.approx(expected)


def test_rear_entry_geometry_matches_the_strategy_document():
    geometry = DockingGeometry()
    plan = plan_dock(Vec2(0.65, 0.0), geometry)

    assert geometry.arc_end == Vec2(-0.634, 0.0)
    assert plan.to_gate.path.end.x == pytest.approx(-0.576)
    assert plan.entry.path.length_m == pytest.approx(0.439, abs=1e-6)
    slow = plan.entry.speed_zones[0]
    assert plan.entry.path.point_at(slow.interval.start_m).x == pytest.approx(-0.30)
    assert (plan.entry.cruise_speed_m_s, slow.speed_m_s) == (0.05, 0.03)


def test_rear_entry_is_refused_beyond_the_limit_found_in_the_strategy_document():
    geometry = DockingGeometry()
    start = Vec2(0.6, 0.5)

    # Without any margin from the edge: the limit of the strategy document.
    plan_dock(start, geometry, SafeZone.square_from_plane_pose(-0.18, 0.0, 0.0, SAFE_HALF_SIDE_M), edge_margin_m=0.0)
    with pytest.raises(PlanningError) as error:
        plan_dock(
            start, geometry, SafeZone.square_from_plane_pose(-0.183, 0.0, 0.0, SAFE_HALF_SIDE_M), edge_margin_m=0.0
        )

    assert error.value.code == "rear_entry_outside_safe_zone"


def test_rear_entry_limit_moves_by_the_edge_margin():
    geometry = DockingGeometry()
    start = Vec2(0.6, 0.5)

    plan_dock(start, geometry, SafeZone.square_from_plane_pose(-0.13, 0.0, 0.0, SAFE_HALF_SIDE_M))  # default 0.05
    with pytest.raises(PlanningError) as error:
        plan_dock(start, geometry, SafeZone.square_from_plane_pose(-0.135, 0.0, 0.0, SAFE_HALF_SIDE_M))

    assert geometry.edge_margin_m == 0.05
    assert error.value.code == "rear_entry_outside_safe_zone"


def _zone(plane_x=0.0):
    return SafeZone.square_from_plane_pose(plane_x, 0.0, 0.0, SAFE_HALF_SIDE_M)


@pytest.mark.parametrize("offset_m", [-0.03, -0.001, 0.0, 0.001, 0.02, 0.049])
def test_start_on_or_near_the_zone_edge_begins_with_a_leg_straight_inward(offset_m):
    # offset_m is the clearance of the start: negative means outside the zone.
    geometry = DockingGeometry()
    zone = _zone()
    start = Vec2(0.3, SAFE_HALF_SIDE_M - offset_m)

    plan = plan_dock(start, geometry, zone).to_gate

    assert plan.return_leg_m > 0.0 and plan.outside_tolerance_m == geometry.start_outside_tolerance_m
    leg_end = plan.path.point_at(plan.return_leg_m)
    assert leg_end.x == pytest.approx(start.x) and leg_end.y < start.y  # straight inward
    assert zone.clearance_m(leg_end) >= geometry.edge_margin_m - 1e-9
    after_leg = [p for p in plan.path.points if plan.path.project(p, 0.0, ahead_m=9.0).progress_m > plan.return_leg_m]
    assert min(zone.clearance_m(p) for p in after_leg) >= geometry.edge_margin_m - 1e-9


def test_start_in_a_corner_is_brought_back_along_the_diagonal():
    zone = _zone()
    start = Vec2(SAFE_HALF_SIDE_M - 0.01, SAFE_HALF_SIDE_M - 0.01)

    plan = plan_dock(start, DockingGeometry(), zone).to_gate

    leg_end = plan.path.point_at(plan.return_leg_m)
    assert leg_end.x < start.x and leg_end.y < start.y
    assert zone.clearance_m(leg_end) >= 0.05 - 1e-9


def test_start_comfortably_inside_the_zone_has_no_return_leg():
    plan = plan_dock(Vec2(0.6, 0.4), DockingGeometry(), _zone()).to_gate

    assert plan.return_leg_m == 0.0 and plan.outside_tolerance_m == 0.0


def test_start_outside_the_zone_by_more_than_the_tolerance_is_refused():
    with pytest.raises(PlanningError) as error:
        plan_dock(Vec2(0.3, SAFE_HALF_SIDE_M + 0.06), DockingGeometry(), _zone())

    assert error.value.code == "start_outside_safe_zone"


def test_return_leg_is_slow_and_the_noisy_start_is_accepted_whatever_the_noise():
    geometry = DockingGeometry()
    # The measured start of a payload sitting on the boundary, with +-1.5 cm of noise, never raises an error.
    for noise in (-0.015, -0.005, 0.0, 0.005, 0.015):
        plan = plan_dock(Vec2(0.3, SAFE_HALF_SIDE_M + noise), geometry, _zone()).to_gate
        assert plan.speed_limit_at(0.0) == geometry.approach_speed_m_s


def test_gate_leg_slows_down_for_the_last_fifteen_centimeters():
    plan = plan_dock(Vec2(0.65, 0.0), DockingGeometry())

    zone = plan.to_gate.speed_zones[0]

    assert zone.interval.end_m - zone.interval.start_m == pytest.approx(0.15)
    assert zone.speed_m_s == 0.05
    assert plan.to_gate.cruise_speed_m_s == 0.10


def test_parked_payload_leaves_backwards_then_stays_clear_of_the_plane():
    geometry = DockingGeometry()
    target = Vec2(0.5, 0.6)

    plan = plan_park(geometry.pickup, target, geometry)

    assert plan.path.start == geometry.pickup
    assert plan.path.end.distance_to(target) < 1e-9
    assert plan.path.point_at(0.3).y == pytest.approx(0.0)
    assert plan.path.point_at(0.3).x < geometry.pickup.x
    plane_clear = PLANE_CIRCLE_RADIUS_M + PAYLOAD_CIRCUMRADIUS_M
    arc_end_index = min(range(len(plan.path.points)), key=lambda i: plan.path.points[i].distance_to(geometry.arc_end))
    after_the_exit = plan.path.points[arc_end_index:]
    assert min(point.distance_to(geometry.disc.center) for point in after_the_exit) >= geometry.disc.radius_m - 1e-6
    assert min(point.distance_to(geometry.disc.center) for point in after_the_exit) > plane_clear
    under_plane = plan.speed_zones[-1]
    assert under_plane.speed_m_s == 0.03
    assert under_plane.interval.end_m == pytest.approx(0.163)


def test_release_point_off_the_axis_is_refused():
    with pytest.raises(PlanningError) as error:
        plan_park(Vec2(-0.137, 0.05), Vec2(0.5, 0.6), DockingGeometry())

    assert error.value.code == "deposit_not_on_axis"


def test_start_equal_to_the_goal_is_refused():
    with pytest.raises(PlanningError) as error:
        plan_around_disc(Vec2(1.0, 0.0), Vec2(1.0, 0.0), _disc())

    assert error.value.code == "start_equals_goal"


# --- The return leg towards the inside is as safe as the rest of the path ------------------------


def _return_leg_points(plan):
    steps = math.ceil(plan.return_leg_m / 0.005)
    return [plan.path.point_at(plan.return_leg_m * index / max(steps, 1)) for index in range(steps + 1)]


@pytest.mark.parametrize("plane_x", [-0.10, 0.15, 0.30])
def test_return_leg_never_enters_the_plane_disc_nor_approaches_the_other_payload(plane_x):
    geometry = DockingGeometry()
    zone = _zone(plane_x)
    other_payloads = [None, Vec2(0.30, 0.55), Vec2(0.55, -0.30), Vec2(-0.30, 0.70)]
    checked = 0
    for other in other_payloads:
        for angle_index in range(24):
            angle = angle_index * math.pi / 12.0
            # Starts on a ring just around the zone boundary, so that every edge and corner is tried.
            half = SAFE_HALF_SIDE_M
            direction = Vec2(math.cos(angle), math.sin(angle))
            scale = half / max(abs(direction.x), abs(direction.y))
            for outside in (-0.04, 0.03):
                center = Vec2(-plane_x, 0.0)  # the DLZ centre, seen from the plane frame
                start = center + direction * (scale + outside)
                try:
                    plan = plan_dock(start, geometry, zone, other_payload=other).to_gate
                except PlanningError:
                    continue
                checked += 1
                for point in _return_leg_points(plan):
                    assert geometry.disc.clearance_m(point) >= -1e-6
                    if other is not None:
                        assert point.distance_to(other) >= geometry.payload_separation_m - 1e-6
    assert checked > 20


def test_return_leg_that_would_end_inside_the_plane_disc_is_refused():
    # The plane sits so far forward that the zone edge is 3 cm from the disc: the way back in leads into it.
    zone = _zone(0.30)
    start = Vec2(SAFE_HALF_SIDE_M - 0.30 + 0.02, 0.0)

    with pytest.raises(PlanningError):
        plan_dock(start, DockingGeometry(), zone)
