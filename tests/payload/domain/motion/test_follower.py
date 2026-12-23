import math
import random

import pytest

from payload.domain.motion.follower import FollowerConfig, MotionDecision, MotionMode, PathFollower, PositionFix
from payload.domain.motion.geometry import Vec2
from payload.domain.motion.path import Interval, Path, PlannedPath, SpeedZone
from payload.domain.motion.planner import DockingGeometry, SafeZone, plan_dock, plan_park
from payload.domain.motion.uncertainty import PositionUncertainty

PLANE_CIRCLE_RADIUS_M = 0.3383
PAYLOAD_CIRCUMRADIUS_M = 0.1039
STEP_S = 0.05
_NO_OFFSET = Vec2(0.0, 0.0)


def _straight_plan(length_m: float = 1.0, **kwargs) -> PlannedPath:
    points = [Vec2(index * 0.01, 0.0) for index in range(round(length_m * 100) + 1)]
    return PlannedPath(path=Path(points), cruise_speed_m_s=kwargs.pop("cruise_speed_m_s", 0.10), **kwargs)


def _fix(position: Vec2, std_m: float, timestamp_s: float) -> PositionFix:
    return PositionFix(position, PositionUncertainty.unbiased_isotropic(std_m), timestamp_s)


def _simulate(
    plan,
    start,
    *,
    yaw=0.0,
    noise_m=0.0,
    claimed_m=None,
    has_fix=lambda t, position: True,
    config=None,
    seed=0,
    limit_s=120.0,
    contact=lambda t, position: False,
    reading_offset=_NO_OFFSET,
):
    """Drive a kinematic payload with the follower and return its true positions and decisions."""
    rng = random.Random(seed)
    follower = PathFollower(plan, config)
    position, time_s = start, 0.0
    trace = []
    while time_s < limit_s:
        fix = None
        if has_fix(time_s, position):
            measured = Vec2(position.x + rng.gauss(0.0, noise_m), position.y + rng.gauss(0.0, noise_m)) + reading_offset
            claimed = noise_m if claimed_m is None else claimed_m
            if callable(claimed):
                claimed = claimed(time_s, position)
            fix = _fix(measured, claimed, time_s)
        decision = follower.step(time_s, yaw, fix, contact=contact(time_s, position))
        trace.append((time_s, position, decision))
        if follower.finished:
            break
        velocity = decision.velocity
        position = position + Vec2(velocity.vx_m_s, velocity.vy_m_s).rotated(yaw) * STEP_S
        yaw += velocity.yaw_rate_rad_s * STEP_S
        time_s += STEP_S
    return trace


def test_noise_free_transit_follows_the_path_and_stops_at_the_gate():
    geometry = DockingGeometry()
    plan = plan_dock(Vec2(0.65, 0.0), geometry).to_gate

    trace = _simulate(plan, Vec2(0.65, 0.0))

    duration_s, final_position, final = trace[-1]
    assert final.mode is MotionMode.ARRIVED
    assert final_position.distance_to(geometry.gate) < 0.03
    assert max(abs(plan.path.project(position, 0.0, ahead_m=3.0).cross_track_m) for _, position, _ in trace) < 0.01
    assert 18.0 < duration_s < 30.0


@pytest.mark.parametrize("seed", range(10))
def test_independent_noise_of_7_mm_on_every_fix_never_brings_the_payload_into_the_plane(seed):
    geometry = DockingGeometry()
    plan = plan_dock(Vec2(0.5, -0.7), geometry).to_gate

    trace = _simulate(plan, Vec2(0.5, -0.7), noise_m=0.007, seed=seed)

    assert trace[-1][2].mode is MotionMode.ARRIVED
    clearest = min(position.distance_to(geometry.disc.center) for _, position, _ in trace[:-1] if position.x > -0.5)
    assert clearest > PLANE_CIRCLE_RADIUS_M + PAYLOAD_CIRCUMRADIUS_M
    assert trace[-1][1].distance_to(geometry.gate) < 0.05


def test_speed_is_limited_when_the_position_is_less_certain():
    plan = _straight_plan()
    follower = PathFollower(plan)
    start = Vec2(0.0, 0.0)

    sure = follower.step(0.0, 0.0, _fix(start, 0.01, 0.0))
    follower_unsure = PathFollower(plan)
    unsure = follower_unsure.step(0.0, 0.0, _fix(start, 0.03, 0.0))
    too_unsure = PathFollower(plan).step(0.0, 0.0, _fix(start, 0.06, 0.0))

    assert sure.velocity.vx_m_s == pytest.approx(0.10)
    assert unsure.velocity.vx_m_s == pytest.approx(0.05)
    assert unsure.mode is MotionMode.CLOSED_LOOP
    assert too_unsure.mode is MotionMode.HOLDING
    assert too_unsure.velocity.vx_m_s == 0.0


def test_lateral_uncertainty_is_what_counts_not_the_uncertainty_along_the_path():
    plan = _straight_plan()
    along_only = PositionUncertainty.unbiased(0.08**2, 0.0, 0.01**2)
    across_only = PositionUncertainty.unbiased(0.01**2, 0.0, 0.08**2)

    fast = PathFollower(plan).step(0.0, 0.0, PositionFix(Vec2(0.0, 0.0), along_only, 0.0))
    stopped = PathFollower(plan).step(0.0, 0.0, PositionFix(Vec2(0.0, 0.0), across_only, 0.0))

    assert fast.velocity.vx_m_s == pytest.approx(0.10)
    assert stopped.mode is MotionMode.HOLDING


def test_position_that_cannot_be_used_stops_the_payload_then_fails_after_the_hold_time():
    plan = _straight_plan()
    config = FollowerConfig(hold_timeout_s=3.0)

    trace = _simulate(plan, Vec2(0.0, 0.0), noise_m=0.0, claimed_m=0.1, config=config)

    modes = [decision.mode for _, _, decision in trace]
    assert set(modes[:-1]) == {MotionMode.HOLDING}
    assert all(decision.velocity.vx_m_s == 0.0 for _, _, decision in trace)
    assert modes[-1] is MotionMode.FAILED
    assert trace[-1][2].failure.code == "position_lost"
    assert trace[-1][0] == pytest.approx(3.0, abs=STEP_S)


def test_payload_resumes_when_the_position_comes_back():
    plan = _straight_plan()

    trace = _simulate(plan, Vec2(0.0, 0.0), has_fix=lambda t, position: not 1.0 <= t < 2.5)

    modes = [decision.mode for t, _, decision in trace if 1.0 <= t < 2.5]
    assert set(modes) == {MotionMode.HOLDING}
    assert trace[-1][2].mode is MotionMode.ARRIVED
    assert trace[-1][1].x == pytest.approx(1.0, abs=0.03)


def test_old_position_is_not_used():
    follower = PathFollower(_straight_plan())

    decision = follower.step(5.0, 0.0, _fix(Vec2(0.0, 0.0), 0.01, 4.0))

    assert decision.mode is MotionMode.HOLDING
    assert decision.hold_reason == "position_lost"


def _entry_with_growing_uncertainty(final_sigma_m, contact=lambda t, position: False):
    """The fusion keeps estimating under the plane, with a sigma that grows from 7 mm at x = -0.30 m."""
    geometry = DockingGeometry()
    entry = plan_dock(Vec2(0.65, 0.0), geometry).entry

    def claimed(t, position):
        under_plane = min(max((position.x + 0.30) / (geometry.pickup.x + 0.30), 0.0), 1.0)
        return 0.007 + under_plane * (final_sigma_m - 0.007)

    return geometry, _simulate(entry, geometry.gate, claimed_m=claimed, contact=contact)


def test_entry_goes_on_under_the_plane_while_the_announced_uncertainty_stays_small():
    def touching(t, position):
        return position.x >= DockingGeometry().pickup.x - 0.005

    geometry, trace = _entry_with_growing_uncertainty(final_sigma_m=0.012, contact=touching)

    assert all(decision.mode is not MotionMode.FAILED for _, _, decision in trace)
    assert {d.hold_reason for _, _, d in trace if d.mode is MotionMode.HOLDING} <= {"waiting_for_contact"}
    assert trace[-1][2].mode is MotionMode.CONTACT
    assert trace[-1][1].x == pytest.approx(geometry.pickup.x, abs=0.03)
    assert all(abs(decision.velocity.vx_m_s) <= 0.03 + 1e-12 for _, position, decision in trace if position.x >= -0.30)


def test_entry_without_contact_always_ends_in_a_clean_failure_never_in_an_arrival():
    geometry, trace = _entry_with_growing_uncertainty(final_sigma_m=0.012)

    final = trace[-1][2]
    assert all(decision.mode is not MotionMode.ARRIVED for _, _, decision in trace)
    assert final.mode is MotionMode.FAILED
    assert final.failure.code == "contact_not_detected"
    assert final.velocity.vx_m_s == 0.0
    overshoot_m = trace[-1][1].x - geometry.pickup.x
    assert 0.0 <= overshoot_m <= geometry.entry_max_overshoot_m + 0.01


@pytest.mark.parametrize("reading_offset_m", [-0.01, 0.01])
def test_the_entry_fails_on_the_estimated_overshoot_not_on_the_physical_one(reading_offset_m):
    geometry = DockingGeometry()
    entry = plan_dock(Vec2(0.65, 0.0), geometry).entry

    trace = _simulate(entry, geometry.gate, reading_offset=Vec2(reading_offset_m, 0.0))

    final = trace[-1][2]
    assert final.failure.code == "contact_not_detected"
    physical_overshoot_m = trace[-1][1].x - geometry.pickup.x
    estimated_overshoot_m = physical_overshoot_m + reading_offset_m
    assert estimated_overshoot_m > geometry.entry_max_overshoot_m
    # The estimate crosses the limit one step before the failure: the physical overshoot is shifted by the offset.
    assert physical_overshoot_m == pytest.approx(geometry.entry_max_overshoot_m - reading_offset_m, abs=0.006)


def test_entry_that_goes_past_its_end_by_more_than_the_allowed_overshoot_fails_for_lack_of_contact():
    geometry = DockingGeometry()
    entry = plan_dock(Vec2(0.65, 0.0), geometry).entry
    beyond = entry.path.end + Vec2(geometry.entry_max_overshoot_m + 0.01, 0.0)

    decision = PathFollower(entry).step(0.0, 0.0, _fix(beyond, 0.005, 0.0))

    assert decision.mode is MotionMode.FAILED
    assert decision.failure.code == "contact_not_detected"


def test_path_without_contact_that_goes_past_its_end_by_more_than_the_allowed_overshoot_fails():
    plan = _straight_plan(0.3, max_overshoot_m=0.02)

    decision = PathFollower(plan).step(0.0, 0.0, _fix(Vec2(0.33, 0.0), 0.005, 0.0))

    assert decision.mode is MotionMode.FAILED
    assert decision.failure.code == "overshoot"


def test_entry_stops_then_fails_when_the_announced_uncertainty_grows_past_the_room_of_the_funnel():
    geometry, trace = _entry_with_growing_uncertainty(final_sigma_m=0.05)

    _, final_position, final = trace[-1]
    assert final.mode is MotionMode.FAILED
    assert final.failure.code == "position_lost"
    assert final_position.x < geometry.pickup.x - 0.02  # it stopped before the end
    assert any(decision.mode is MotionMode.HOLDING for _, _, decision in trace)


def test_without_any_position_the_payload_never_moves():
    plan = _straight_plan(2.0)

    trace = _simulate(plan, Vec2(0.0, 0.0), has_fix=lambda t, position: False)

    assert all(decision.velocity.vx_m_s == 0.0 for _, _, decision in trace)
    assert trace[-1][2].mode is MotionMode.FAILED
    assert trace[-1][2].failure.code == "position_lost"
    assert trace[-1][0] == pytest.approx(2.0, abs=STEP_S)


def test_a_flickering_position_ends_in_a_failure_instead_of_resetting_the_hold_counter():
    plan = _straight_plan(5.0)

    # One usable position out of two: the payload creeps, but the hold time keeps adding up.
    def flicker(t, position):
        return round(t / STEP_S) % 2 == 0

    trace = _simulate(plan, Vec2(0.0, 0.0), has_fix=flicker, limit_s=60.0)

    assert trace[-1][2].mode is MotionMode.FAILED
    assert trace[-1][2].failure.code == "position_lost"
    assert trace[-1][0] < 10.0


def test_a_mostly_available_position_with_rare_gaps_does_not_fail():
    plan = _straight_plan(1.0)

    # One cycle lost out of ten: the hold counter drains faster than it fills.
    def rare_gaps(t, position):
        return t > 5.0 or round(t / STEP_S) % 10 != 0 or t == 0.0

    trace = _simulate(plan, Vec2(0.0, 0.0), has_fix=rare_gaps)

    assert trace[-1][2].mode is MotionMode.ARRIVED


def test_payload_that_overshoots_the_end_comes_back_to_it():
    plan = _straight_plan(0.3)

    trace = _simulate(plan, Vec2(0.35, 0.0))

    assert trace[0][2].velocity.vx_m_s < 0.0
    assert trace[0][2].cross_track_m == pytest.approx(0.0)
    assert trace[-1][2].mode is MotionMode.ARRIVED
    assert trace[-1][1].x == pytest.approx(0.3, abs=0.03)


def test_arrival_that_the_uncertainty_never_allows_to_confirm_ends_in_a_failure():
    plan = _straight_plan()
    config = FollowerConfig(arrival_timeout_s=4.0)

    trace = _simulate(plan, Vec2(0.0, 0.0), claimed_m=0.03, config=config)

    final = trace[-1][2]
    assert final.mode is MotionMode.FAILED
    assert final.failure.code == "arrival_not_confirmed"
    assert trace[-1][1].x == pytest.approx(1.0, abs=0.03)


def test_far_from_the_path_with_good_position_is_a_failure():
    plan = _straight_plan()
    follower = PathFollower(plan)

    decision = follower.step(0.0, 0.0, _fix(Vec2(0.5, 0.15), 0.01, 0.0))

    assert decision.mode is MotionMode.FAILED
    assert decision.failure.code == "off_path"


def test_entry_is_given_up_beyond_what_the_funnel_can_catch_while_the_transit_allows_more():
    plans = plan_dock(Vec2(0.65, 0.0), DockingGeometry())
    offset = Vec2(0.0, 0.07)

    on_entry = PathFollower(plans.entry).step(0.0, 0.0, _fix(plans.entry.path.start + offset, 0.01, 0.0))
    on_transit = PathFollower(plans.to_gate).step(0.0, 0.0, _fix(plans.to_gate.path.start + offset, 0.01, 0.0))

    assert on_entry.mode is MotionMode.FAILED
    assert on_entry.failure.code == "off_path"
    assert on_transit.mode is MotionMode.CLOSED_LOOP


def test_far_from_the_path_with_poor_position_waits_instead_of_failing():
    plan = _straight_plan()
    follower = PathFollower(plan)

    decision = follower.step(0.0, 0.0, _fix(Vec2(0.5, 0.15), 0.06, 0.0))

    assert decision.mode is MotionMode.HOLDING
    assert decision.hold_reason == "uncertain_position"


def test_velocity_is_given_in_the_payload_frame():
    plan = _straight_plan()

    decision = PathFollower(plan).step(0.0, math.pi / 2.0, _fix(Vec2(0.0, 0.0), 0.01, 0.0))

    assert decision.velocity.vx_m_s == pytest.approx(0.0, abs=1e-9)
    assert decision.velocity.vy_m_s == pytest.approx(-0.10)


def test_heading_is_corrected_towards_the_planned_orientation_with_a_rate_limit():
    plan = _straight_plan(yaw_rad=0.5)
    follower = PathFollower(plan)

    far = follower.step(0.0, 0.0, _fix(Vec2(0.0, 0.0), 0.01, 0.0))
    near = follower.step(0.1, 0.49, _fix(Vec2(0.0, 0.0), 0.01, 0.1))

    assert far.velocity.yaw_rate_rad_s == pytest.approx(0.3)
    assert near.velocity.yaw_rate_rad_s == pytest.approx(0.01)


def test_payload_leaves_from_under_the_plane_and_parks_without_touching_it():
    geometry = DockingGeometry()
    target = Vec2(0.5, 0.6)
    plan = plan_park(geometry.pickup, target, geometry)

    trace = _simulate(
        plan,
        geometry.pickup,
        noise_m=0.007,
        # No beacon under the plane: the fusion still gives a position, with a larger announced sigma.
        claimed_m=lambda t, position: 0.012 if -0.30 <= position.x <= -0.1 and abs(position.y) < 0.1 else 0.007,
    )

    assert trace[-1][2].mode is MotionMode.ARRIVED
    assert trace[-1][1].distance_to(target) < 0.05
    beside_the_plane = [position for _, position, _ in trace if position.y > 0.1]
    clearest = min(position.distance_to(geometry.disc.center) for position in beside_the_plane)
    assert clearest > PLANE_CIRCLE_RADIUS_M + PAYLOAD_CIRCUMRADIUS_M


# --- Interruptions of the caller --------------------------------------------------------------


def test_a_long_interruption_without_a_position_counts_as_lost_time():
    follower = PathFollower(_straight_plan())
    follower.step(0.0, 0.0, _fix(Vec2(0.5, 0.0), 0.005, 0.0))

    decision = follower.step(3.0, 0.0, None)

    assert decision.mode is MotionMode.FAILED
    assert decision.failure.code == "position_lost"


def test_a_long_interruption_followed_by_a_fresh_but_too_uncertain_position_counts_as_lost_time():
    follower = PathFollower(_straight_plan())
    follower.step(0.0, 0.0, _fix(Vec2(0.5, 0.0), 0.005, 0.0))

    decision = follower.step(3.0, 0.0, _fix(Vec2(0.5, 0.0), 0.06, 3.0))

    assert decision.mode is MotionMode.FAILED
    assert decision.failure.code == "position_lost"


def test_an_interruption_longer_than_a_position_stays_fresh_cannot_confirm_an_arrival():
    follower = PathFollower(_straight_plan())
    end = Vec2(1.0, 0.0)
    for index in range(13):
        follower.step(index * STEP_S, 0.0, _fix(end, 0.005, index * STEP_S))

    # Nothing was seen between 0.6 s and 1.0 s: the second at the end is not the one that is held.
    decision = follower.step(1.0, 0.0, _fix(end, 0.005, 1.0))
    assert decision.mode is MotionMode.CLOSED_LOOP

    for index in range(1, 21):
        decision = follower.step(1.0 + index * STEP_S, 0.0, _fix(end, 0.005, 1.0 + index * STEP_S))
    assert decision.mode is MotionMode.ARRIVED


def test_a_short_gap_between_two_calls_keeps_the_arrival_count_going():
    follower = PathFollower(_straight_plan())
    end = Vec2(1.0, 0.0)

    for index in range(5):
        decision = follower.step(index * 0.25, 0.0, _fix(end, 0.005, index * 0.25))

    assert decision.mode is MotionMode.ARRIVED


# --- Corner between two legs ------------------------------------------------------------------


def _corner_plan(**kwargs) -> PlannedPath:
    # Along +x to (1, 0), then a 90 degree turn to the left along +y.
    points = [Vec2(index / 100.0, 0.0) for index in range(101)] + [Vec2(1.0, index / 100.0) for index in range(1, 101)]
    return PlannedPath(path=Path(points), cruise_speed_m_s=0.10, **kwargs)


def _follower_with_the_progress_at_the_corner(timestamp_s: float = 0.0) -> PathFollower:
    follower = PathFollower(_corner_plan())
    for index, x in enumerate((0.4, 0.8, 1.0)):
        follower.step(timestamp_s + index * STEP_S, 0.0, _fix(Vec2(x, 0.0), 0.005, timestamp_s + index * STEP_S))
    return follower


def test_the_command_follows_the_leg_the_position_is_on_when_the_progress_is_already_at_the_corner():
    follower = _follower_with_the_progress_at_the_corner()

    # The position came back onto the first leg: the command must go along it, not straight to the second one.
    decision = follower.step(0.15, 0.0, _fix(Vec2(0.90, 0.02), 0.005, 0.15))

    assert decision.velocity.vx_m_s > 0.05
    assert abs(decision.velocity.vy_m_s) < 0.05


def test_a_position_past_the_corner_on_the_outside_of_the_turn_is_sent_along_the_second_leg():
    follower = PathFollower(_corner_plan())
    for index, x in enumerate((0.4, 0.8, 0.995)):
        follower.step(index * STEP_S, 0.0, _fix(Vec2(x, 0.0), 0.005, index * STEP_S))

    decision = follower.step(0.15, 0.0, _fix(Vec2(1.03, -0.02), 0.005, 0.15))

    assert decision.velocity.vy_m_s > 0.05


def test_the_speed_limit_of_the_leg_the_position_is_on_holds_when_the_projection_steps_back():
    slow_then_fast = (SpeedZone(Interval(0.0, 0.5), 0.03), SpeedZone(Interval(0.5, 1.0), 0.10))
    follower = PathFollower(_straight_plan(speed_zones=slow_then_fast))
    follower.step(0.0, 0.0, _fix(Vec2(0.4, 0.0), 0.005, 0.0))
    follower.step(0.05, 0.0, _fix(Vec2(0.52, 0.0), 0.005, 0.05))

    # The progress is in the fast stretch, but the position is back in the slow one.
    decision = follower.step(0.10, 0.0, _fix(Vec2(0.48, 0.0), 0.005, 0.10))

    assert decision.velocity.vx_m_s <= 0.03 + 1e-9


# --- Safe zone geofence ------------------------------------------------------------------------

_ZONE = SafeZone.square_from_plane_pose(0.0, 0.0, 0.0, 0.8153)


def _inward_leg_plan(**kwargs):
    # Starts 3 cm outside the +x edge of the zone and heads inward, then runs along y.
    points = [Vec2(0.8453 - index * 0.01, 0.0) for index in range(11)]
    points += [Vec2(0.7453, index * 0.01) for index in range(1, 51)]
    return PlannedPath(path=Path(points), cruise_speed_m_s=0.10, **kwargs)


def test_a_payload_that_started_just_outside_moves_back_in_on_the_return_leg():
    plan = _inward_leg_plan(return_leg_m=0.10, outside_tolerance_m=0.05)
    follower = PathFollower(plan, zone=_ZONE)

    decision = follower.step(0.0, 0.0, _fix(Vec2(0.8453, 0.0), 0.005, 0.0))

    assert decision.mode is MotionMode.CLOSED_LOOP
    assert decision.velocity.vx_m_s < 0.0


def test_the_return_leg_never_commands_a_motion_away_from_the_inside_while_outside():
    plan = _inward_leg_plan(return_leg_m=0.10, outside_tolerance_m=0.05)
    # The path is 2 cm further out than the position: the correction alone would push outward.
    follower = PathFollower(plan, zone=_ZONE)

    decision = follower.step(0.0, 0.0, _fix(Vec2(0.8353, 0.02), 0.005, 0.0))

    assert decision.velocity.vx_m_s <= 0.0


def test_starting_further_outside_than_the_tolerance_is_refused_even_on_the_return_leg():
    plan = _inward_leg_plan(return_leg_m=0.10, outside_tolerance_m=0.05)
    follower = PathFollower(plan, zone=_ZONE)

    decision = follower.step(0.0, 0.0, _fix(Vec2(0.8453 + 0.05, 0.0), 0.005, 0.0))

    assert decision.mode is MotionMode.FAILED
    assert decision.failure.code == "outside_safe_zone"


def test_being_outside_is_refused_on_a_path_that_has_no_return_leg():
    plan = _inward_leg_plan()
    follower = PathFollower(plan, zone=_ZONE)

    # 3 cm outside the edge, within three sigma (3.3 cm): only a real return leg may tolerate that.
    decision = follower.step(0.0, 0.0, _fix(Vec2(0.8453, 0.0), 0.011, 0.0))

    assert decision.mode is MotionMode.FAILED
    assert decision.failure.code == "outside_safe_zone"


def test_being_outside_after_the_return_leg_is_refused():
    plan = _inward_leg_plan(return_leg_m=0.10, outside_tolerance_m=0.05)
    follower = PathFollower(plan, zone=_ZONE)
    follower.step(0.0, 0.0, _fix(Vec2(0.7453, 0.0), 0.005, 0.0))

    decision = follower.step(0.05, 0.0, _fix(Vec2(0.83, 0.20), 0.005, 0.05))

    assert decision.mode is MotionMode.FAILED
    assert decision.failure.code == "outside_safe_zone"


def test_the_geofence_does_not_slow_a_payload_that_is_far_from_every_edge():
    plan = _straight_plan()
    free = PathFollower(plan).step(0.0, 0.0, _fix(Vec2(0.0, 0.02), 0.01, 0.0))
    fenced = PathFollower(plan, zone=_ZONE).step(0.0, 0.0, _fix(Vec2(0.0, 0.02), 0.01, 0.0))

    assert fenced.velocity == free.velocity


def test_both_edges_are_respected_in_a_corner_of_the_zone():
    zone = _ZONE
    plan = PlannedPath(path=Path([Vec2(0.70, 0.70), Vec2(0.81, 0.81)]), cruise_speed_m_s=0.10)
    follower = PathFollower(plan, zone=zone)

    # 2 cm from both edges, on a path that leads out through the corner: both outward parts must go.
    decision = follower.step(0.0, 0.0, _fix(Vec2(0.795, 0.795), 0.01, 0.0))

    assert decision.velocity.vx_m_s <= 1e-12 and decision.velocity.vy_m_s <= 1e-12


def _follower_driven_to(plan, progress_m):
    """A follower that has been fed exact positions along the path up to the given progress."""
    follower = PathFollower(plan)
    time_s = 0.0
    for distance_m in [index * 0.2 for index in range(int(progress_m / 0.2) + 1)] + [progress_m]:
        follower.step(time_s, 0.0, _fix(plan.path.point_at(distance_m), 0.005, time_s))
        time_s += STEP_S
    return follower, time_s


def test_the_exit_is_limited_to_the_funnel_only_under_the_plane_not_further_along():
    geometry = DockingGeometry()
    plan = plan_park(geometry.pickup, Vec2(0.5, 0.6), geometry)
    exit_length_m = geometry.pickup.x - geometry.arc_end.x
    beyond_m = exit_length_m + 0.3

    under_plane = PathFollower(plan).step(0.0, 0.0, _fix(Vec2(-0.30, 0.07), 0.005, 0.0))
    further, time_s = _follower_driven_to(plan, beyond_m)
    offset = plan.path.tangent_at(beyond_m).left_normal() * 0.07
    further_decision = further.step(time_s, 0.0, _fix(plan.path.point_at(beyond_m) + offset, 0.005, time_s))

    assert under_plane.mode is MotionMode.FAILED and under_plane.failure.code == "off_path"
    assert further_decision.mode is MotionMode.CLOSED_LOOP


def test_the_exit_needs_the_small_uncertainty_of_the_funnel_only_under_the_plane():
    geometry = DockingGeometry()
    plan = plan_park(geometry.pickup, Vec2(0.5, 0.6), geometry)
    exit_length_m = geometry.pickup.x - geometry.arc_end.x
    beyond_m = exit_length_m + 0.3

    under_plane = PathFollower(plan).step(0.0, 0.0, _fix(Vec2(-0.30, 0.0), 0.03, 0.0))
    further, time_s = _follower_driven_to(plan, beyond_m)
    further_decision = further.step(time_s, 0.0, _fix(plan.path.point_at(beyond_m), 0.03, time_s))

    assert under_plane.mode is MotionMode.HOLDING
    assert further_decision.mode is MotionMode.CLOSED_LOOP


@pytest.mark.parametrize("outside_m", [0.0, 0.03, 0.045])
def test_payload_that_landed_just_outside_the_zone_comes_back_in_and_reaches_the_gate(outside_m):
    geometry = DockingGeometry()
    start = Vec2(0.4, 0.8153 + outside_m)
    plan = plan_dock(start, geometry, _ZONE).to_gate
    follower = PathFollower(plan, zone=_ZONE)

    first = follower.step(0.0, 0.0, _fix(start, 0.007, 0.0))
    trace = _simulate_with_zone(plan, start)

    assert first.mode is MotionMode.CLOSED_LOOP and first.velocity.vy_m_s < 0.0
    assert trace[-1][2].mode is MotionMode.ARRIVED
    assert trace[-1][1].distance_to(geometry.gate) < 0.05


def _simulate_with_zone(plan, start):
    follower = PathFollower(plan, zone=_ZONE)
    position, time_s, trace = start, 0.0, []
    rng = random.Random(1)
    while time_s < 120.0:
        measured = Vec2(position.x + rng.gauss(0.0, 0.007), position.y + rng.gauss(0.0, 0.007))
        decision = follower.step(time_s, 0.0, _fix(measured, 0.007, time_s))
        trace.append((time_s, position, decision))
        if follower.finished:
            break
        position = position + Vec2(decision.velocity.vx_m_s, decision.velocity.vy_m_s) * STEP_S
        time_s += STEP_S
    return trace


def test_noise_at_the_edge_of_the_arrival_tolerance_ends_in_a_failure_and_not_in_a_wait_for_ever():
    plan = _straight_plan(0.3)
    follower = PathFollower(plan, FollowerConfig(arrival_timeout_s=5.0))
    time_s, decision = 0.0, None

    # The measured position alternates between just inside and just outside the 3 cm tolerance.
    while not follower.finished and time_s < 30.0:
        offset = 0.025 if round(time_s / STEP_S) % 2 == 0 else 0.035
        decision = follower.step(time_s, 0.0, _fix(Vec2(0.3 - offset, 0.0), 0.005, time_s))
        time_s += STEP_S

    assert follower.finished and time_s < 8.0
    assert decision.mode is MotionMode.FAILED and decision.failure.code == "arrival_not_confirmed"


def test_the_arrival_timeout_restarts_when_the_payload_really_moves_away_from_the_end():
    plan = _straight_plan(0.5)
    follower = PathFollower(plan, FollowerConfig(arrival_timeout_s=5.0))

    def at(distance_from_end_m, time_s):
        return follower.step(time_s, 0.0, _fix(Vec2(0.5 - distance_from_end_m, 0.0), 0.03, time_s))

    for index in range(60):  # 3 s near the end, with a position too uncertain to confirm the arrival
        at(0.05, index * STEP_S)
    for index in range(60, 80):  # 1 s well away from it
        at(0.30, index * STEP_S)
    for index in range(80, 130):  # 2.5 s near it again: 5 s counted from the first visit would be over
        decision = at(0.05, index * STEP_S)

    assert not follower.finished and decision.mode is MotionMode.CLOSED_LOOP


# --- A contact is a success only where the path ends on contact ---------------------------------


def test_contact_on_the_transit_is_an_unexpected_contact_and_stops_the_payload():
    plan = plan_dock(Vec2(0.65, 0.0), DockingGeometry()).to_gate
    follower = PathFollower(plan)
    follower.step(0.0, 0.0, _fix(plan.path.start, 0.007, 0.0))

    decision = follower.step(0.05, 0.0, _fix(plan.path.start, 0.007, 0.05), contact=True)

    assert decision.velocity.vx_m_s == 0.0 and decision.velocity.vy_m_s == 0.0
    assert decision.mode is MotionMode.FAILED
    assert decision.failure.code == "unexpected_contact"
    assert follower.finished


def test_contact_while_parking_is_an_unexpected_contact_and_stops_the_payload():
    geometry = DockingGeometry()
    plan = plan_park(geometry.pickup, Vec2(0.5, 0.6), geometry)
    follower = PathFollower(plan)

    decision = follower.step(0.0, 0.0, _fix(geometry.pickup, 0.007, 0.0), contact=True)

    assert decision.mode is MotionMode.FAILED
    assert decision.failure.code == "unexpected_contact"
    assert decision.velocity.vx_m_s == 0.0 and decision.velocity.vy_m_s == 0.0


def test_contact_is_unexpected_even_without_any_position():
    decision = PathFollower(_straight_plan()).step(0.0, 0.0, None, contact=True)

    assert decision.mode is MotionMode.FAILED and decision.failure.code == "unexpected_contact"


def test_contact_on_the_entry_is_the_success():
    entry = plan_dock(Vec2(0.65, 0.0), DockingGeometry()).entry

    decision = PathFollower(entry).step(0.0, 0.0, _fix(Vec2(-0.2, 0.0), 0.007, 0.0), contact=True)

    assert decision.mode is MotionMode.CONTACT and decision.failure is None


# --- Leaving from under the plane needs the fusion to stay precise -----------------------------


def test_released_payload_with_a_sigma_of_3_cm_holds_then_fails_without_ever_moving():
    geometry = DockingGeometry()
    plan = plan_park(geometry.pickup, Vec2(0.5, 0.6), geometry)
    follower = PathFollower(plan)
    decisions, time_s = [], 0.0

    while not follower.finished and time_s < 10.0:
        decisions.append(follower.step(time_s, 0.0, _fix(geometry.pickup, 0.03, time_s)))
        time_s += STEP_S

    assert decisions[0].mode is MotionMode.HOLDING and decisions[0].hold_reason == "uncertain_position"
    assert all(d.velocity.vx_m_s == 0.0 and d.velocity.vy_m_s == 0.0 for d in decisions)
    assert all(d.progress_m == 0.0 for d in decisions)
    assert decisions[-1].mode is MotionMode.FAILED and decisions[-1].failure.code == "position_lost"
    assert time_s == pytest.approx(2.0, abs=0.1)


# --- A systematic error (bias bound) adds to the random spread in the room beside the path -------


def _biased_fix(
    position: Vec2, std_m: float, bias_x_m: float, bias_y_m: float, timestamp_s: float = 0.0
) -> PositionFix:
    uncertainty = PositionUncertainty.from_covariance(std_m**2, 0.0, std_m**2, bias_x_m, bias_y_m)
    return PositionFix(position, uncertainty, timestamp_s)


def _entry_step(offset_m: float, std_m: float, bias_x_m: float, bias_y_m: float) -> MotionDecision:
    entry = plan_dock(Vec2(0.65, 0.0), DockingGeometry()).entry
    fix = _biased_fix(entry.path.start + Vec2(0.0, offset_m), std_m, bias_x_m, bias_y_m)
    return PathFollower(entry).step(0.0, 0.0, fix)


def test_a_small_bias_and_spread_still_fit_in_the_room_of_the_funnel():
    # 1.5 cm of bias and 1 cm of spread: 1.5 + 3 x 1 = 4.5 cm, inside the 6 cm of the funnel.
    decision = _entry_step(0.0, 0.01, 0.0, 0.015)

    assert decision.mode is MotionMode.CLOSED_LOOP


def test_a_bias_that_leaves_no_room_for_the_spread_stops_the_payload():
    # 3 cm of bias and 1.2 cm of spread: 3 + 3 x 1.2 = 6.6 cm, more than the 6 cm of the funnel.
    decision = _entry_step(0.0, 0.012, 0.0, 0.03)

    assert decision.mode is MotionMode.HOLDING
    assert decision.hold_reason == "uncertain_position"
    assert decision.velocity.vx_m_s == 0.0


def test_a_bias_along_the_path_does_not_use_up_the_lateral_room():
    decision = _entry_step(0.0, 0.01, 0.05, 0.0)

    assert decision.mode is MotionMode.CLOSED_LOOP


@pytest.mark.parametrize(
    ("bias_y_m", "mode"), [(0.03 - 1e-6, MotionMode.CLOSED_LOOP), (0.03 + 1e-6, MotionMode.HOLDING)]
)
def test_the_lateral_room_is_exactly_the_bias_plus_three_sigma(bias_y_m, mode):
    assert _entry_step(0.0, 0.01, 0.0, bias_y_m).mode is mode


def test_the_error_from_the_path_and_the_bias_and_the_spread_are_each_counted_once():
    # The estimate is 3 cm off the path: 3 + 1.5 + 3 x 1 = 7.5 cm needed in a funnel of 6 cm.
    too_much = _entry_step(0.03, 0.01, 0.0, 0.015)
    # 1 cm off the path: 1 + 1.5 + 3 = 5.5 cm fits. Counting the spread twice would have stopped it.
    fits = _entry_step(0.01, 0.01, 0.0, 0.015)

    assert too_much.mode is MotionMode.HOLDING
    assert too_much.hold_reason == "uncertain_position"
    assert fits.mode is MotionMode.CLOSED_LOOP


@pytest.mark.parametrize(
    ("offset_m", "mode"), [(0.06 - 0.045 - 1e-6, MotionMode.CLOSED_LOOP), (0.06 - 0.045 + 1e-6, MotionMode.HOLDING)]
)
def test_the_combined_room_is_exact_at_the_threshold(offset_m, mode):
    assert _entry_step(offset_m, 0.01, 0.0, 0.015).mode is mode


def test_beyond_the_room_with_a_good_position_it_is_still_a_failure_not_a_wait():
    decision = _entry_step(0.07, 0.01, 0.0, 0.015)

    assert decision.mode is MotionMode.FAILED
    assert decision.failure.code == "off_path"


def test_the_transit_has_a_larger_room_for_the_same_bias():
    plan = _straight_plan()
    fits = PathFollower(plan).step(0.0, 0.0, _biased_fix(Vec2(0.0, 0.05), 0.01, 0.0, 0.02))
    too_much = PathFollower(plan).step(0.0, 0.0, _biased_fix(Vec2(0.0, 0.07), 0.01, 0.0, 0.02))

    assert fits.mode is MotionMode.CLOSED_LOOP
    assert too_much.mode is MotionMode.HOLDING


def test_speed_drops_when_the_bias_and_the_spread_use_up_half_of_the_room():
    plan = _straight_plan()  # room of 11.8 cm, so half of it is 5.9 cm
    full = PathFollower(plan).step(0.0, 0.0, _biased_fix(Vec2(0.0, 0.0), 0.01, 0.0, 0.0289))
    slowed = PathFollower(plan).step(0.0, 0.0, _biased_fix(Vec2(0.0, 0.0), 0.01, 0.0, 0.0291))

    assert full.velocity.vx_m_s == pytest.approx(0.10)
    assert slowed.velocity.vx_m_s == pytest.approx(0.05)


# --- The bias bound counts when the payload approaches an edge of the zone ----------------------


def _towards_the_edge_plan(cruise_speed_m_s: float = 0.10) -> PlannedPath:
    return PlannedPath(path=Path([Vec2(0.70, 0.0), Vec2(1.0, 0.0)]), cruise_speed_m_s=cruise_speed_m_s)


_FIVE_CM_FROM_THE_EDGE = Vec2(0.8153 - 0.05, 0.0)


def test_the_bias_keeps_the_payload_from_an_edge_that_the_spread_alone_would_allow():
    plan = _towards_the_edge_plan()
    spread_only = PathFollower(plan, zone=_ZONE).step(0.0, 0.0, _biased_fix(_FIVE_CM_FROM_THE_EDGE, 0.01, 0.0, 0.0))
    with_bias = PathFollower(plan, zone=_ZONE).step(0.0, 0.0, _biased_fix(_FIVE_CM_FROM_THE_EDGE, 0.01, 0.03, 0.0))

    assert spread_only.velocity.vx_m_s > 0.0
    assert with_bias.velocity.vx_m_s <= 1e-12


def test_a_bias_along_the_edge_does_not_keep_the_payload_from_it():
    decision = PathFollower(_towards_the_edge_plan(), zone=_ZONE).step(
        0.0, 0.0, _biased_fix(_FIVE_CM_FROM_THE_EDGE, 0.01, 0.0, 0.03)
    )

    assert decision.velocity.vx_m_s > 0.0


def test_each_fix_brings_its_own_bias_so_a_bias_that_grows_stops_the_approach():
    follower = PathFollower(_towards_the_edge_plan(), zone=_ZONE)

    before = follower.step(0.0, 0.0, _biased_fix(_FIVE_CM_FROM_THE_EDGE, 0.01, 0.005, 0.0, 0.0))
    after = follower.step(0.05, 0.0, _biased_fix(_FIVE_CM_FROM_THE_EDGE, 0.01, 0.03, 0.0, 0.05))

    assert before.velocity.vx_m_s > 0.0
    assert after.velocity.vx_m_s <= 1e-12


def test_the_bias_does_not_widen_what_is_accepted_outside_the_zone_on_the_return_leg():
    plan = _inward_leg_plan(return_leg_m=0.10, outside_tolerance_m=0.05)
    # 3 cm outside plus the 5 cm of tolerance and 3 x 0.5 cm of spread is 6.5 cm: 7 cm outside is refused.
    outside_m = 0.07
    decision = PathFollower(plan, zone=_ZONE).step(
        0.0, 0.0, _biased_fix(Vec2(0.8153 + outside_m, 0.0), 0.005, 0.10, 0.10)
    )

    assert decision.mode is MotionMode.FAILED
    assert decision.failure.code == "outside_safe_zone"


# --- The arrival at the gate is an estimated one: the bias bound does not enter it ----------------


def test_the_arrival_at_the_gate_does_not_depend_on_the_bias_bound():
    plan = _straight_plan(0.3)
    follower = PathFollower(plan)
    end = plan.path.end

    decisions = [
        follower.step(index * 0.1, 0.0, _biased_fix(end, 0.005, 0.0154, 0.0154, index * 0.1)) for index in range(15)
    ]

    assert decisions[-1].mode is MotionMode.ARRIVED


# --- A single time budget for the entry, counted from its first step ------------------------------


def _stuck_entry(duration_s: float, config: FollowerConfig | None = None, step_s: float = 0.1):
    entry = plan_dock(Vec2(0.65, 0.0), DockingGeometry()).entry
    follower = PathFollower(entry, config)
    decisions, time_s = [], 0.0
    while time_s <= duration_s:
        decisions.append((time_s, follower.step(time_s, 0.0, _fix(entry.path.start, 0.005, time_s))))
        time_s += step_s
    return decisions


def test_an_entry_that_does_not_end_in_time_fails_whatever_it_is_doing():
    decisions = _stuck_entry(25.0, FollowerConfig(entry_budget_s=5.0))

    first_failure = next(time_s for time_s, decision in decisions if decision.mode is MotionMode.FAILED)
    final = decisions[-1][1]
    assert first_failure == pytest.approx(5.0, abs=0.15)
    assert final.failure.code == "entry_budget_exceeded"
    assert final.velocity.vx_m_s == 0.0
    assert all(decision.mode is MotionMode.CLOSED_LOOP for time_s, decision in decisions if time_s < 4.9)


def test_the_budget_counts_the_time_spent_waiting_as_well():
    entry = plan_dock(Vec2(0.65, 0.0), DockingGeometry()).entry
    follower = PathFollower(entry, FollowerConfig(entry_budget_s=1.5, hold_timeout_s=10.0))
    decisions = [
        follower.step(index * 0.1, 0.0, _biased_fix(entry.path.start, 0.01, 0.0, 0.035, index * 0.1))
        for index in range(25)
    ]

    assert decisions[5].mode is MotionMode.HOLDING
    assert decisions[-1].failure.code == "entry_budget_exceeded"


def test_a_contact_before_the_end_of_the_budget_is_still_a_success():
    entry = plan_dock(Vec2(0.65, 0.0), DockingGeometry()).entry
    follower = PathFollower(entry, FollowerConfig(entry_budget_s=5.0))
    follower.step(0.0, 0.0, _fix(entry.path.start, 0.005, 0.0))

    decision = follower.step(4.9, 0.0, _fix(entry.path.start, 0.005, 4.9), contact=True)

    assert decision.mode is MotionMode.CONTACT


def test_the_default_budget_is_longer_than_a_nominal_entry_and_its_overshoot():
    nominal_s = 0.276 / 0.05 + 0.163 / 0.03 + 0.03 / 0.03

    assert FollowerConfig().entry_budget_s > nominal_s


# --- The freshness of a position comes from its timestamp: an older one never replaces a newer one ---


def test_a_position_older_than_the_last_one_used_is_not_used():
    follower = PathFollower(_straight_plan())
    follower.step(1.0, 0.0, _fix(Vec2(0.10, 0.0), 0.005, 1.0))

    decision = follower.step(1.05, 0.0, _fix(Vec2(0.05, 0.0), 0.005, 0.9))

    assert decision.mode is MotionMode.HOLDING
    assert decision.hold_reason == "position_out_of_order"


def test_the_same_position_sent_again_is_used_until_it_is_too_old():
    follower = PathFollower(_straight_plan())
    fix = _fix(Vec2(0.10, 0.0), 0.005, 1.0)

    first = follower.step(1.0, 0.0, fix)
    repeated = follower.step(1.2, 0.0, fix)
    too_old = follower.step(1.4, 0.0, fix)

    assert first.mode is MotionMode.CLOSED_LOOP
    assert repeated.mode is MotionMode.CLOSED_LOOP
    assert too_old.mode is MotionMode.HOLDING
    assert too_old.hold_reason == "position_lost"


def test_the_order_is_checked_again_after_a_gap_in_the_positions():
    follower = PathFollower(_straight_plan())
    follower.step(1.0, 0.0, _fix(Vec2(0.10, 0.0), 0.005, 1.0))
    follower.step(1.1, 0.0, None)

    decision = follower.step(1.2, 0.0, _fix(Vec2(0.05, 0.0), 0.005, 0.95))

    assert decision.hold_reason == "position_out_of_order"


# --- Exactly at a limit: what is decided when the room or the reach is equal to it ------------------

_EXACT = FollowerConfig(hard_cross_track_m=0.125)  # a power of two over ten: exact in binary, so equality is real


def _lateral_step(offset_m: float, std_m: float, bias_y_m: float) -> MotionDecision:
    fix = _biased_fix(Vec2(0.30, offset_m), std_m, 0.0, bias_y_m)
    return PathFollower(_straight_plan(), _EXACT).step(0.0, 0.0, fix)


def test_a_reach_exactly_equal_to_the_room_still_fits():
    assert _lateral_step(0.0, 0.0, 0.125).mode is MotionMode.CLOSED_LOOP


def test_a_reach_a_hair_above_the_room_waits():
    decision = _lateral_step(0.0, 0.0, 0.125 + 1e-9)

    assert decision.mode is MotionMode.HOLDING
    assert decision.hold_reason == "uncertain_position"


def test_an_estimate_exactly_on_the_limit_fails_on_the_path_rather_than_waiting():
    decision = _lateral_step(0.125, 0.0, 0.01)

    assert decision.mode is MotionMode.FAILED
    assert decision.failure.code == "off_path"


def test_an_estimate_a_hair_inside_the_limit_waits_when_the_reach_crosses_it():
    decision = _lateral_step(0.125 - 1e-9, 0.0, 0.01)

    assert decision.mode is MotionMode.HOLDING
    assert decision.hold_reason == "uncertain_position"


# --- Next to an edge of the zone: equal or just above the reach, and the step that follows ------------

_STD_M = 0.01
_REACH_M = 3.0 * _STD_M
_CONTROL_PERIOD_S = 0.05
_NEXT_MOVE_M = 0.10 * _CONTROL_PERIOD_S


def _edge_step(clearance_m: float) -> MotionDecision:
    fix = _biased_fix(Vec2(0.8153 - clearance_m, 0.0), _STD_M, 0.0, 0.0)
    return PathFollower(_towards_the_edge_plan(), zone=_ZONE).step(0.0, 0.0, fix)


def test_an_edge_that_is_just_within_reach_stops_the_approach():
    assert _edge_step(_REACH_M - 1e-6).velocity.vx_m_s <= 1e-12


def test_an_edge_that_is_beyond_the_reach_and_the_next_move_still_allows_the_approach():
    # 0.10 m/s for one 0.05 s control period moves the payload 5 mm before the next position arrives.
    assert _edge_step(_REACH_M + _NEXT_MOVE_M + 1e-6).velocity.vx_m_s > 0.0


def test_an_edge_that_the_next_move_would_bring_inside_the_reach_stops_the_approach():
    assert _edge_step(_REACH_M + _NEXT_MOVE_M - 1e-6).velocity.vx_m_s <= 1e-12


def test_whatever_the_distance_the_commanded_move_never_ends_inside_the_reach():
    # 30 mm to the edge with a 30 mm reach and a 5 mm move towards it would leave -5 mm: that is not allowed.
    for clearance_m in (0.031, 0.033, 0.0349, 0.0351, 0.04, 0.06):
        decision = _edge_step(clearance_m)

        after_the_move_m = clearance_m - decision.velocity.vx_m_s * _CONTROL_PERIOD_S
        assert after_the_move_m >= _REACH_M - 1e-9


def test_a_slower_commanded_move_needs_less_room_than_a_faster_one():
    plan = _towards_the_edge_plan(cruise_speed_m_s=0.05)
    fix = _biased_fix(Vec2(0.8153 - (_REACH_M + 0.003), 0.0), _STD_M, 0.0, 0.0)

    assert PathFollower(plan, zone=_ZONE).step(0.0, 0.0, fix).velocity.vx_m_s > 0.0
    assert _edge_step(_REACH_M + 0.003).velocity.vx_m_s <= 1e-12


def test_the_control_period_must_be_positive():
    with pytest.raises(ValueError):
        FollowerConfig(control_period_s=0.0)


# --- The entry budget: real elapsed time on one follower, and the priority of a contact ------------


def test_a_path_that_does_not_end_on_contact_has_no_entry_budget_however_long_it_takes():
    follower = PathFollower(_straight_plan(), FollowerConfig(entry_budget_s=1.0))
    follower.step(0.0, 0.0, _fix(Vec2(0.0, 0.0), 0.005, 0.0))

    decision = follower.step(25.0, 0.0, _fix(Vec2(0.0, 0.0), 0.005, 25.0))

    assert decision.mode is MotionMode.CLOSED_LOOP


def _entry_follower(budget_s: float = 5.0) -> tuple[PathFollower, Vec2]:
    entry = plan_dock(Vec2(0.65, 0.0), DockingGeometry()).entry
    return PathFollower(entry, FollowerConfig(entry_budget_s=budget_s)), entry.path.start


def test_without_any_contact_the_entry_fails_when_the_budget_ends():
    follower, start = _entry_follower()
    follower.step(0.0, 0.0, _fix(start, 0.005, 0.0))

    decision = follower.step(5.1, 0.0, _fix(start, 0.005, 5.1))

    assert decision.mode is MotionMode.FAILED
    assert decision.failure.code == "entry_budget_exceeded"


def test_a_contact_in_the_first_step_after_the_budget_still_counts_because_it_is_a_fact_not_a_forecast():
    follower, start = _entry_follower()
    follower.step(0.0, 0.0, _fix(start, 0.005, 0.0))

    decision = follower.step(5.1, 0.0, _fix(start, 0.005, 5.1), contact=True)

    assert decision.mode is MotionMode.CONTACT


def test_a_contact_after_the_budget_was_declared_exceeded_changes_nothing():
    follower, start = _entry_follower()
    follower.step(0.0, 0.0, _fix(start, 0.005, 0.0))
    follower.step(5.1, 0.0, _fix(start, 0.005, 5.1))

    decision = follower.step(5.2, 0.0, _fix(start, 0.005, 5.2), contact=True)

    assert decision.mode is MotionMode.FAILED
    assert decision.failure.code == "entry_budget_exceeded"


def test_a_contact_at_exactly_the_end_of_the_budget_is_a_success():
    follower, start = _entry_follower()
    follower.step(0.0, 0.0, _fix(start, 0.005, 0.0))

    assert follower.step(5.0, 0.0, _fix(start, 0.005, 5.0), contact=True).mode is MotionMode.CONTACT


def test_a_move_that_leaves_the_edge_exactly_at_the_reach_is_allowed():
    # Powers of two only, so that "exactly at the reach" is exact: 0.25 - 0.25 x 0.5 = 0.125 = the bias bound.
    zone = SafeZone.square_from_plane_pose(0.0, 0.0, 0.0, 1.0)
    plan = PlannedPath(path=Path([Vec2(0.5, 0.0), Vec2(1.5, 0.0)]), cruise_speed_m_s=0.25)
    follower = PathFollower(plan, FollowerConfig(control_period_s=0.5), zone=zone)

    decision = follower.step(0.0, 0.0, _biased_fix(Vec2(0.75, 0.0), 0.0, 0.125, 0.0))

    assert decision.velocity.vx_m_s == pytest.approx(0.25)
