"""
Safety rules of the payload motion: the other payload, the DLZ edge, the end of the entry under the
plane, the way out from under it, and the timings and thresholds of the strategy document.
"""

import math

import pytest

from payload.domain.motion.follower import FollowerConfig, MotionMode, PathFollower, PositionFix
from payload.domain.motion.geometry import Vec2
from payload.domain.motion.path import Path, PlannedPath
from payload.domain.motion.planner import DockingGeometry, PlanningError, SafeZone, plan_dock, plan_park
from payload.domain.motion.uncertainty import PositionUncertainty

SAFE_HALF_SIDE_M = 0.8153  # 1.2192 - 0.1039 - 0.30, strategy document
MIN_SEPARATION_M = 0.408  # 2 x 0.104 + 0.20, strategy document
STEP_S = 0.05


def _fix(position: Vec2, std_m: float, timestamp_s: float) -> PositionFix:
    return PositionFix(position, PositionUncertainty.unbiased_isotropic(std_m), timestamp_s)


def _straight_plan(length_m: float = 1.0, **kwargs) -> PlannedPath:
    points = [Vec2(index * 0.01, 0.0) for index in range(round(length_m * 100) + 1)]
    return PlannedPath(path=Path(points), cruise_speed_m_s=kwargs.pop("cruise_speed_m_s", 0.10), **kwargs)


# --- The other payload is an obstacle -------------------------------------------------------


def test_transit_keeps_its_distance_from_the_other_payload():
    geometry = DockingGeometry()
    start = Vec2(0.65, 0.0)
    # The other payload sits right on the shortest way around the plane (counter-clockwise side).
    other = Vec2(-0.074, 0.60)

    plan = plan_dock(start, geometry, other_payload=other)

    closest = min(point.distance_to(other) for point in plan.to_gate.path.points)
    assert closest >= MIN_SEPARATION_M


def test_parking_keeps_its_distance_from_the_other_payload():
    geometry = DockingGeometry()
    # At y = 0.45 the rear axis is free and the onward path has to go around the other side of the plane.
    other = Vec2(-0.62, 0.45)

    path = plan_park(Vec2(-0.137, 0.0), Vec2(0.45, 0.55), geometry, other_payload=other).path

    assert min(point.distance_to(other) for point in path.points) >= MIN_SEPARATION_M


@pytest.mark.parametrize("other", [Vec2(-0.62, 0.35), Vec2(-0.45, 0.35), Vec2(-0.30, -0.40), Vec2(-0.62, 0.0)])
def test_no_exit_when_the_other_payload_is_too_close_to_the_rear_axis(other):
    # The rear axis, from under the plane to the end of the arc, is the only exit: a payload closer
    # than the minimum separation to any of its points leaves no path, and the plan is refused.
    with pytest.raises(PlanningError) as error:
        plan_park(Vec2(-0.137, 0.0), Vec2(0.45, 0.55), DockingGeometry(), other_payload=other)

    assert error.value.code == "other_payload_in_the_way"


def test_the_exit_is_free_when_the_other_payload_stays_clear_of_the_rear_axis():
    # Just beyond the separation from every point of the axis: the way out is open.
    path = plan_park(Vec2(-0.137, 0.0), Vec2(0.45, 0.55), DockingGeometry(), other_payload=Vec2(-0.40, 0.42)).path

    assert path.length_m > 0.0


def test_no_path_when_the_other_payload_blocks_both_sides():
    geometry = DockingGeometry()
    zone = SafeZone.square_from_plane_pose(0.0, 0.0, 0.0, SAFE_HALF_SIDE_M)

    # Waiting on the rear axis, the other payload blocks the arc end that every transit must reach.
    with pytest.raises(PlanningError) as error:
        plan_dock(Vec2(0.65, 0.0), geometry, zone, other_payload=Vec2(-0.80, 0.0))

    assert error.value.code == "other_payload_in_the_way"


# --- The DLZ edge: a margin when planning, a geofence while moving -------------------------


@pytest.mark.parametrize("plane_x", [0.0, 0.10, 0.15])
@pytest.mark.parametrize("start", [Vec2(0.3, 0.6), Vec2(0.5, -0.4), Vec2(-0.2, 0.62)])
def test_planned_path_keeps_a_margin_from_the_safe_zone_edge(plane_x, start):
    margin_m = 0.05
    geometry = DockingGeometry()
    zone = SafeZone.square_from_plane_pose(plane_x, 0.0, 0.0, SAFE_HALF_SIDE_M)

    # Every start here has a way round the plane within the margin: a refusal would be a failure of the planner.
    plan = plan_dock(start, geometry, zone, edge_margin_m=margin_m)

    assert min(zone.clearance_m(point) for point in plan.to_gate.path.points) >= margin_m - 1e-9


def test_follower_stops_when_the_position_leaves_the_safe_zone():
    # Plane at the DLZ centre, aligned: the safe zone edge is x = +0.8153 in the plane frame too.
    zone = SafeZone.square_from_plane_pose(0.0, 0.0, 0.0, SAFE_HALF_SIDE_M)
    plan = PlannedPath(path=Path([Vec2(0.60, 0.0), Vec2(0.60, 0.50)]), cruise_speed_m_s=0.10)
    follower = PathFollower(plan, zone=zone)

    decision = follower.step(0.0, 0.0, _fix(Vec2(0.83, 0.10), 0.005, 0.0))

    assert decision.velocity.vx_m_s == 0.0 and decision.velocity.vy_m_s == 0.0
    assert decision.mode is MotionMode.FAILED
    assert decision.failure.code == "outside_safe_zone"


def test_follower_never_commands_a_velocity_towards_the_edge_when_close_to_it():
    zone = SafeZone.square_from_plane_pose(0.0, 0.0, 0.0, SAFE_HALF_SIDE_M)
    # A path that hugs the edge (the planner margin should prevent it, the follower must not rely on it).
    plan = PlannedPath(path=Path([Vec2(0.81, 0.0), Vec2(0.81, 0.50)]), cruise_speed_m_s=0.10)
    follower = PathFollower(plan, zone=zone)

    # Inside the zone, 25 mm from the edge, which is within 3 sigma; the path is on the edge side,
    # so a plain cross-track correction would push towards the edge.
    decision = follower.step(0.0, 0.0, _fix(Vec2(0.79, 0.10), 0.01, 0.0))

    assert decision.velocity.vx_m_s <= 0.0  # +x in the body frame is +x in the plane frame here


# --- No arrival without a measured position, and a contact input ---------------------------


def test_entry_never_reports_arrival_from_commanded_velocity_alone():
    geometry = DockingGeometry()
    entry = plan_dock(Vec2(0.65, 0.0), geometry).entry
    follower = PathFollower(entry, FollowerConfig(hold_timeout_s=2.0))
    position, time_s = geometry.gate, 0.0
    decisions = []

    while time_s < 30.0 and not follower.finished:
        fix = _fix(position, 0.007, time_s) if position.x < -0.30 else None
        decision = follower.step(time_s, 0.0, fix)
        decisions.append(decision)
        position = position + Vec2(decision.velocity.vx_m_s, decision.velocity.vy_m_s) * STEP_S
        time_s += STEP_S

    assert all(decision.mode is not MotionMode.ARRIVED for decision in decisions)


def test_contact_stops_the_payload_at_once():
    geometry = DockingGeometry()
    entry = plan_dock(Vec2(0.65, 0.0), geometry).entry
    follower = PathFollower(entry)

    moving = follower.step(0.0, 0.0, _fix(Vec2(-0.40, 0.0), 0.007, 0.0), contact=False)
    touched = follower.step(0.05, 0.0, _fix(Vec2(-0.398, 0.0), 0.007, 0.05), contact=True)

    assert moving.velocity.vx_m_s > 0.0
    assert touched.velocity.vx_m_s == 0.0 and touched.velocity.vy_m_s == 0.0
    assert touched.mode is MotionMode.CONTACT
    assert follower.finished


def test_arrival_needs_a_position_certain_enough():
    plan = _straight_plan(0.3)
    follower = PathFollower(plan)

    decisions = [follower.step(index * STEP_S, 0.0, _fix(Vec2(0.30, 0.0), 0.05, index * STEP_S)) for index in range(60)]

    assert all(decision.mode is not MotionMode.ARRIVED for decision in decisions)


# --- Leaving from under the plane has the limits of the entry ------------------------------


def test_exit_from_under_the_plane_keeps_the_entry_orientation():
    geometry = DockingGeometry()

    plan = plan_park(Vec2(-0.137, 0.0), Vec2(0.45, 0.55), geometry)

    assert plan.yaw_rad == pytest.approx(geometry.entry_yaw_rad)


def test_exit_from_under_the_plane_fails_when_far_off_the_axis():
    geometry = DockingGeometry()
    plan = plan_park(Vec2(-0.137, 0.0), Vec2(0.45, 0.55), geometry)
    follower = PathFollower(plan)

    # Under the plane, 80 mm off the axis, with a certain position: beyond the 60 mm capture.
    decision = follower.step(0.0, 0.0, _fix(Vec2(-0.20, 0.08), 0.005, 0.0))

    assert decision.velocity.vx_m_s == 0.0 and decision.velocity.vy_m_s == 0.0
    assert decision.mode in {MotionMode.FAILED, MotionMode.HOLDING}


# --- Timings and thresholds from the strategy document -------------------------------------


def test_position_older_than_0_3_s_stops_the_payload():
    follower = PathFollower(_straight_plan())

    decision = follower.step(1.35, 0.0, _fix(Vec2(0.0, 0.0), 0.01, 1.0))

    assert decision.mode is MotionMode.HOLDING


def test_payload_gives_up_after_2_s_without_position():
    follower = PathFollower(_straight_plan())
    follower.step(0.0, 0.0, _fix(Vec2(0.0, 0.0), 0.01, 0.0))

    decision = None
    for index in range(1, 45):
        decision = follower.step(index * STEP_S, 0.0, None)

    assert decision.mode is MotionMode.FAILED
    assert decision.failure.code == "position_lost"


def test_lateral_uncertainty_too_large_for_the_room_beside_the_path_stops_the_payload():
    # Transit: 0.118 m of room beside the path. 3 sigma must fit in it, so 5 cm of lateral
    # standard deviation (3 sigma = 15 cm) is too much to move.
    follower = PathFollower(_straight_plan())

    decision = follower.step(0.0, 0.0, _fix(Vec2(0.0, 0.0), 0.05, 0.0))

    assert decision.mode is MotionMode.HOLDING


def test_position_from_the_future_is_not_used():
    follower = PathFollower(_straight_plan())

    decision = follower.step(1.0, 0.0, _fix(Vec2(0.0, 0.0), 0.01, 1.5))

    assert decision.mode is MotionMode.HOLDING


# --- Landing assumption: plane forward of the DLZ centre, same orientation -------------------


@pytest.mark.parametrize("plane_x", [0.0, 0.10, 0.20])
@pytest.mark.parametrize("plane_y", [-0.05, 0.0, 0.05])
@pytest.mark.parametrize("yaw_deg", [-5.0, 0.0, 5.0])
def test_rear_entry_is_accepted_for_the_expected_landing_spread(plane_x, plane_y, yaw_deg):
    # Provisional spread: to replace by the landing simulation results.
    zone = SafeZone.square_from_plane_pose(plane_x, plane_y, math.radians(yaw_deg), SAFE_HALF_SIDE_M)

    plan = plan_dock(Vec2(0.30, 0.65), DockingGeometry(), zone)

    assert all(zone.clearance_m(point) >= 0.0 for point in plan.to_gate.path.points)
