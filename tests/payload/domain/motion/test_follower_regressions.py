import pytest

from payload.domain.motion.follower import MotionMode, PathFollower, PositionFix
from payload.domain.motion.geometry import Vec2
from payload.domain.motion.planner import DockingGeometry, plan_dock, plan_park
from payload.domain.motion.uncertainty import PositionUncertainty
from payload.domain.motion.zone import SafeZone

GEOMETRY = DockingGeometry()
ZONE = SafeZone.square_from_plane_pose(0.0, 0.0, 0.0, 0.8153)
PERIOD = 0.05


def _fix(p, t, sigma_x=0.001):
    return PositionFix(p, PositionUncertainty.unbiased(sigma_x**2, 0.0, 0.001**2), t)


def _park_at_edge():
    plan = plan_park(GEOMETRY.pickup, Vec2(-0.7653, 0.0), GEOMETRY, ZONE)
    follower = PathFollower(plan, zone=ZONE)
    follower.step(0.0, 0.0, _fix(Vec2(-0.53, 0.0), 0.0))
    return follower


@pytest.mark.parametrize("clearance_m", [0.0015, 0.003])
def test_reusing_a_fix_cannot_spend_the_same_edge_clearance_on_each_step(clearance_m):
    follower = _park_at_edge()
    actual = Vec2(-0.8153 + clearance_m, 0.0)
    bias = Vec2(0.060, 0.0)
    fix = PositionFix(actual + bias, PositionUncertainty(0.0, 0.0, 0.0, bias.x, bias.y), 6.0)

    for i in range(6):
        decision = follower.step(6.0 + i * PERIOD, 0.0, fix)
        if i == 0:
            assert decision.velocity.vx_m_s < 0.0
        actual += Vec2(decision.velocity.vx_m_s, decision.velocity.vy_m_s) * PERIOD
        assert ZONE.clearance_m(actual) >= 0.0

    assert decision.velocity.vx_m_s == 0.0
    fresh = follower.step(6.3, 0.0, _fix(actual, 6.3))
    assert fresh.mode is MotionMode.CLOSED_LOOP
    assert fresh.velocity.vx_m_s > 0.0


@pytest.mark.parametrize("y", [0.0, -0.00006])
def test_an_unreachable_parking_position_reports_a_blocked_zone_even_with_lateral_drift(y):
    follower = _park_at_edge()
    # 12 cm of longitudinal reach at 11.9 cm from the edge, still over 6 cm from the target.
    position = Vec2(-0.6963, y)
    for i in range(50):
        t = PERIOD * (i + 1)
        decision = follower.step(t, 0.0, _fix(position, t, sigma_x=0.04))
        assert decision.velocity.vx_m_s == decision.velocity.vy_m_s == 0.0
        if follower.finished:
            break
        assert decision.mode is MotionMode.HOLDING
        assert decision.hold_reason == "zone_blocked"

    assert decision.mode is MotionMode.FAILED
    assert decision.failure.code == "zone_blocked"


@pytest.mark.parametrize("side", [-1, 1])
@pytest.mark.parametrize(("gate_x", "offset"), [(-0.576, 0.061), (-0.576, 0.120), (-0.60, 0.150)])
def test_lateral_error_in_the_funnel_cannot_project_onto_the_next_arc(side, gate_x, offset):
    geometry = DockingGeometry(gate_x_m=gate_x)
    plan = plan_park(geometry.pickup, Vec2(0.45, side * 0.55), geometry)
    follower = PathFollower(plan)
    first = follower.step(0.0, 0.0, _fix(Vec2(-0.565, side * 0.056), 0.0))
    assert first.mode is MotionMode.CLOSED_LOOP

    decision = follower.step(0.1, 0.0, _fix(Vec2(gate_x + 0.006, side * offset), 0.1))

    assert decision.mode is MotionMode.FAILED
    assert decision.failure.code == "off_path"
    assert decision.velocity.vx_m_s == decision.velocity.vy_m_s == 0.0


def test_a_position_close_to_the_next_arc_stays_aligned_until_leaving_the_funnel():
    plan = plan_park(GEOMETRY.pickup, Vec2(0.45, 0.55), GEOMETRY)
    follower = PathFollower(plan)
    first = follower.step(0.0, 0.0, _fix(Vec2(-0.61, 0.027), 0.0))
    assert first.velocity.vx_m_s < 0.0
    assert first.velocity.vy_m_s < 0.0

    after = follower.step(0.1, 0.0, _fix(Vec2(GEOMETRY.arc_end.x - 0.001, 0.027), 0.1))
    assert after.velocity.vy_m_s > 0.0


@pytest.mark.parametrize("corrected_x", [-0.292, -0.29049])
def test_a_correction_larger_than_the_search_window_restores_the_previous_speed_limit(corrected_x):
    plan = plan_park(GEOMETRY.pickup, Vec2(0.5, 0.6), GEOMETRY)
    follower = PathFollower(plan)
    spike = follower.step(0.0, 0.0, _fix(Vec2(-0.36, 0.0), 0.0, sigma_x=0.03))
    corrected = follower.step(PERIOD, 0.0, _fix(Vec2(corrected_x, 0.0), PERIOD))

    # A 90 mm longitudinal reach at x = -360 mm still overlaps the slow zone.
    assert 0.0 < -spike.velocity.vx_m_s <= GEOMETRY.entry_slow_speed_m_s
    assert corrected.progress_m == spike.progress_m
    assert 0.0 < -corrected.velocity.vx_m_s <= GEOMETRY.entry_slow_speed_m_s

    precise = follower.step(2 * PERIOD, 0.0, _fix(Vec2(-0.36, 0.0), 2 * PERIOD))
    assert -precise.velocity.vx_m_s == pytest.approx(GEOMETRY.transit_speed_m_s)


def test_gate_braking_uses_distance_from_current_position_after_a_single_optimistic_fix():
    position = Vec2(-0.64, 0.0)
    follower = PathFollower(plan_dock(position, GEOMETRY).to_gate)
    for i in range(300):
        t = i * PERIOD
        fix = _fix(Vec2(-0.577, 0.0), t, sigma_x=0.03) if i == 6 else _fix(position, t)
        decision = follower.step(t, 0.0, fix)
        if i == 7:
            assert decision.remaining_m == pytest.approx(position.distance_to(GEOMETRY.gate))
            assert decision.velocity.vx_m_s > 0.03
        if follower.finished:
            break
        position += Vec2(decision.velocity.vx_m_s, decision.velocity.vy_m_s) * PERIOD

    assert decision.mode is MotionMode.ARRIVED


def test_gate_confirmation_requires_heading_and_its_uncertainty_to_fit_for_the_whole_hold():
    plan = plan_dock(Vec2(-0.70, 0.0), GEOMETRY).to_gate
    follower = PathFollower(plan)
    for i in range(80):
        t = i * PERIOD
        yaw = 0.25 if i < 25 else 0.03
        bound = 0.08 if i < 50 else 0.01
        decision = follower.step(t, yaw, _fix(GEOMETRY.gate, t), yaw_error_rad=bound)
        if i < 70:
            assert decision.mode is MotionMode.CLOSED_LOOP
            assert decision.velocity.yaw_rate_rad_s < 0.0
        else:
            assert decision.mode is MotionMode.ARRIVED
            break
