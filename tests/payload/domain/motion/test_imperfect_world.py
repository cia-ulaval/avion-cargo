"""
Whole docking drives with the defects of the real world, to check that the follower degrades cleanly.

The transit must keep the payload away from the plane and inside the DLZ whatever the defect. The
entry goes under the plane on purpose, so it is judged on its own limits: the funnel, the
overshoot and the contact.
"""

import math
import random
from collections import deque
from dataclasses import dataclass

import pytest

from payload.domain.motion.follower import MotionMode, PathFollower, PositionFix
from payload.domain.motion.geometry import Vec2
from payload.domain.motion.planner import DockingGeometry, SafeZone, plan_dock
from payload.domain.motion.uncertainty import PositionUncertainty

STEP_S = 0.05
PLANE_KEEP_OUT_M = 0.3383 + 0.1039
SAFE_HALF_SIDE_M = 0.8153
STARTS = [Vec2(0.65, 0.0), Vec2(0.5, -0.45), Vec2(0.35, 0.62)]
ZONE = SafeZone.square_from_plane_pose(0.10, 0.0, 0.0, SAFE_HALF_SIDE_M)


@dataclass
class World:
    speed_scale: float = 1.0  # the payload really moves at this multiple of the commanded speed
    yaw_bias_rad: float = 0.0  # the heading given to the follower is the true one plus this
    latency_s: float = 0.0  # the position is this old when it is used
    noise_m: float = 0.007  # true standard deviation of the measured position
    claimed_m: float = 0.007  # standard deviation announced with it
    dropout: tuple[float, float] | None = None  # no position from this time to that time, on the arc only
    seed: int = 0


@dataclass
class Outcome:
    mode: MotionMode
    failure_code: str | None
    closest_to_plane_m: float
    closest_to_edge_m: float
    positions: list
    duration_s: float


def _drive(plan, start, world, zone=ZONE, geometry=None, contact_x=None):
    geometry = geometry or DockingGeometry()
    rng = random.Random(world.seed)
    follower = PathFollower(plan, zone=zone)
    position, yaw, time_s = start, 0.0, 0.0
    history = deque([(0.0, start)])
    positions = [start]
    dropout_started = None
    decision = None
    while time_s < 200.0:
        history.append((time_s, position))
        delayed = next((p for t, p in reversed(history) if t <= time_s - world.latency_s), history[0][1])
        stamp_s = max(time_s - world.latency_s, 0.0)
        on_arc = abs(position.distance_to(geometry.disc.center) - geometry.disc.radius_m) < 0.02
        lost = False
        if world.dropout is not None and on_arc:
            dropout_started = time_s if dropout_started is None else dropout_started
            lost = time_s - dropout_started < (world.dropout[1] - world.dropout[0])
        fix = None
        if not lost:
            measured = Vec2(delayed.x + rng.gauss(0.0, world.noise_m), delayed.y + rng.gauss(0.0, world.noise_m))
            fix = PositionFix(measured, PositionUncertainty.unbiased_isotropic(world.claimed_m), stamp_s)
        touching = contact_x is not None and position.x >= contact_x
        decision = follower.step(time_s, yaw + world.yaw_bias_rad, fix, contact=touching)
        if follower.finished:
            break
        # The body velocity turns the real heading into the plane frame: the follower's heading bias is not undone.
        velocity = Vec2(decision.velocity.vx_m_s, decision.velocity.vy_m_s).rotated(yaw)
        position = position + velocity * (world.speed_scale * STEP_S)
        yaw += decision.velocity.yaw_rate_rad_s * STEP_S
        positions.append(position)
        time_s += STEP_S
    assert decision is not None
    return Outcome(
        mode=decision.mode,
        failure_code=decision.failure.code if decision.failure else None,
        closest_to_plane_m=min(p.distance_to(geometry.disc.center) for p in positions),
        closest_to_edge_m=min(zone.clearance_m(p) for p in positions) if zone is not None else math.inf,
        positions=positions,
        duration_s=time_s,
    )


def _transit(start, world, **kwargs):
    plan = plan_dock(start, DockingGeometry(), ZONE).to_gate
    return _drive(plan, start, world, **kwargs)


def _assert_safe_transit(outcome):
    # Distance between the payload centre and the centre of the plane's disc: 0.3383 + 0.1039 = 0.442 m is contact.
    assert outcome.closest_to_plane_m >= PLANE_KEEP_OUT_M
    assert outcome.closest_to_edge_m >= 0.0


@pytest.mark.parametrize("start", STARTS)
@pytest.mark.parametrize("speed_scale", [0.8, 1.2])
def test_transit_with_a_speed_error_of_20_percent_stays_clear_of_the_plane_and_inside_the_zone(start, speed_scale):
    outcome = _transit(start, World(speed_scale=speed_scale))

    _assert_safe_transit(outcome)
    assert outcome.mode is MotionMode.ARRIVED
    assert outcome.positions[-1].distance_to(DockingGeometry().gate) < 0.05


@pytest.mark.parametrize("start", STARTS)
@pytest.mark.parametrize("bias_deg", [-5.0, -3.0, 3.0, 5.0])
def test_transit_with_a_heading_wrong_by_a_few_degrees_stays_clear_of_the_plane_and_inside_the_zone(start, bias_deg):
    outcome = _transit(start, World(yaw_bias_rad=math.radians(bias_deg)))

    _assert_safe_transit(outcome)
    assert outcome.mode is MotionMode.ARRIVED


@pytest.mark.parametrize("start", STARTS)
def test_a_wrong_heading_really_bends_the_path(start):
    """The payload moves with its real heading, so a heading error given to the follower must show in the path."""
    claimed = World().claimed_m
    exact = _transit(start, World(noise_m=0.0, claimed_m=claimed))
    biased = _transit(start, World(noise_m=0.0, claimed_m=claimed, yaw_bias_rad=math.radians(5.0)))

    shared = min(len(exact.positions), len(biased.positions))
    gap_m = max(a.distance_to(b) for a, b in zip(exact.positions[:shared], biased.positions[:shared]))

    assert gap_m > 0.003


@pytest.mark.parametrize("start", STARTS)
def test_transit_with_a_position_that_is_0_2_s_old_stays_clear_of_the_plane_and_inside_the_zone(start):
    outcome = _transit(start, World(latency_s=0.2))

    _assert_safe_transit(outcome)
    assert outcome.mode is MotionMode.ARRIVED


@pytest.mark.parametrize("start", STARTS)
def test_transit_with_every_defect_at_once_stays_clear_of_the_plane_and_inside_the_zone(start):
    world = World(speed_scale=1.2, yaw_bias_rad=math.radians(3.0), latency_s=0.2)

    outcome = _transit(start, world)

    _assert_safe_transit(outcome)
    assert outcome.mode in {MotionMode.ARRIVED, MotionMode.FAILED}


@pytest.mark.parametrize("start", STARTS)
def test_a_short_loss_of_the_position_in_the_curve_does_not_bring_the_payload_into_the_plane(start):
    outcome = _transit(start, World(dropout=(0.0, 1.0)))

    _assert_safe_transit(outcome)
    assert outcome.mode is MotionMode.ARRIVED


@pytest.mark.parametrize("start", STARTS)
def test_a_long_loss_of_the_position_in_the_curve_ends_in_a_stop_and_a_clean_failure(start):
    outcome = _transit(start, World(dropout=(0.0, 3.0)))

    _assert_safe_transit(outcome)
    assert outcome.mode is MotionMode.FAILED
    assert outcome.failure_code == "position_lost"


@pytest.mark.parametrize("start", STARTS)
@pytest.mark.parametrize("seed", range(5))
def test_an_announced_uncertainty_four_times_too_small_still_ends_cleanly(start, seed, capsys):
    """
    Safety cannot be promised when the fusion underestimates its error. What is checked is that the
    follower ends in a coherent final mode, and the worst distances are printed (run with -s) to be
    reported as a known limit.
    """
    world = World(noise_m=0.028, claimed_m=0.007, seed=seed)

    outcome = _transit(start, world)

    assert outcome.mode in {MotionMode.ARRIVED, MotionMode.FAILED}
    assert (outcome.mode is MotionMode.FAILED) == (outcome.failure_code is not None)
    with capsys.disabled():
        print(
            f"\n[sigma x4 too small] start={start} seed={seed} mode={outcome.mode.value} "
            f"closest to the plane centre={outcome.closest_to_plane_m:.3f} m (limit {PLANE_KEEP_OUT_M:.3f}), "
            f"closest to the edge={outcome.closest_to_edge_m:.3f} m"
        )


@pytest.mark.parametrize("speed_scale", [0.8, 1.2])
@pytest.mark.parametrize("bias_deg", [-5.0, 0.0, 5.0])
def test_entry_with_the_same_defects_stays_in_the_funnel_and_ends_on_the_contact(speed_scale, bias_deg):
    geometry = DockingGeometry()
    entry = plan_dock(Vec2(0.65, 0.0), geometry, ZONE).entry
    world = World(speed_scale=speed_scale, yaw_bias_rad=math.radians(bias_deg), latency_s=0.2)

    outcome = _drive(entry, geometry.gate, world, contact_x=geometry.pickup.x)

    assert outcome.mode is MotionMode.CONTACT
    assert max(abs(position.y) for position in outcome.positions) < geometry.entry_capture_m
    assert outcome.positions[-1].x - geometry.pickup.x < 0.02
