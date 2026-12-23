import pytest

from payload.domain.motion.geometry import Vec2
from payload.domain.motion.path import Interval, LateralZone, Path, PlannedPath, SpeedZone


def _corner_path() -> Path:
    points = [Vec2(index / 100.0, 0.0) for index in range(101)] + [Vec2(1.0, index / 100.0) for index in range(1, 101)]
    return Path(points)


def test_path_length_and_position_by_distance():
    path = _corner_path()

    assert path.length_m == pytest.approx(2.0)
    assert path.point_at(0.5).x == pytest.approx(0.5)
    assert path.point_at(0.5).y == pytest.approx(0.0)
    assert path.point_at(1.5).x == pytest.approx(1.0)
    assert path.point_at(1.5).y == pytest.approx(0.5)
    assert path.point_at(99.0).x == pytest.approx(1.0)
    assert path.point_at(99.0).y == pytest.approx(1.0)


def test_cross_track_is_positive_on_the_left_of_the_direction_of_travel():
    path = _corner_path()

    left = path.project(Vec2(0.5, 0.03), hint_m=0.5)
    right = path.project(Vec2(0.5, -0.03), hint_m=0.5)

    assert left.progress_m == pytest.approx(0.5)
    assert left.cross_track_m == pytest.approx(0.03)
    assert right.cross_track_m == pytest.approx(-0.03)


def test_projection_near_a_corner_stays_on_the_nearest_leg():
    path = _corner_path()

    before = path.project(Vec2(0.97, 0.01), hint_m=0.9)
    after = path.project(Vec2(0.99, 0.12), hint_m=1.0)

    assert before.progress_m == pytest.approx(0.97)
    assert before.cross_track_m == pytest.approx(0.01)
    assert after.progress_m == pytest.approx(1.12)
    assert after.cross_track_m == pytest.approx(0.01)


def test_projection_gives_the_direction_of_the_leg_it_lands_on():
    path = _corner_path()

    on_first = path.project(Vec2(0.5, 0.02), hint_m=0.5)
    on_second = path.project(Vec2(1.02, 0.5), hint_m=1.4)

    assert (on_first.tangent.x, on_first.tangent.y) == pytest.approx((1.0, 0.0))
    assert (on_second.tangent.x, on_second.tangent.y) == pytest.approx((0.0, 1.0))


def test_a_point_equally_close_to_both_legs_of_a_corner_takes_the_leg_after_it():
    path = _corner_path()

    outside_the_turn = path.project(Vec2(1.03, -0.02), hint_m=0.99)

    assert (outside_the_turn.tangent.x, outside_the_turn.tangent.y) == pytest.approx((0.0, 1.0))


def test_point_beyond_the_end_has_no_cross_track_error_of_its_own():
    path = Path([Vec2(index / 100.0, 0.0) for index in range(101)])

    beyond = path.project(Vec2(1.05, 0.0), hint_m=0.9)
    beside = path.project(Vec2(1.05, 0.02), hint_m=0.9)

    assert beyond.progress_m == pytest.approx(1.0)
    assert beyond.cross_track_m == pytest.approx(0.0)
    assert beside.cross_track_m == pytest.approx(0.02)


def test_search_window_does_not_jump_to_a_later_part_of_the_path():
    points = [Vec2(index / 100.0, 0.0) for index in range(101)]
    points += [Vec2(1.0 - index / 100.0, 0.02) for index in range(1, 101)]
    path = Path(points)

    projection = path.project(Vec2(0.5, 0.015), hint_m=0.5, ahead_m=0.2)

    assert projection.progress_m == pytest.approx(0.5)


def test_speed_limit_is_the_lowest_of_the_cruise_speed_and_the_zones():
    plan = PlannedPath(
        path=_corner_path(),
        cruise_speed_m_s=0.10,
        speed_zones=(SpeedZone(Interval(1.0, 2.0), 0.05), SpeedZone(Interval(1.8, 2.0), 0.03)),
    )

    assert plan.speed_limit_at(0.5) == 0.10
    assert plan.speed_limit_at(1.5) == 0.05
    assert plan.speed_limit_at(1.9) == 0.03


def test_a_lateral_zone_tightens_the_limit_on_its_stretch_only():
    plan = PlannedPath(
        path=_corner_path(),
        cruise_speed_m_s=0.10,
        lateral_zones=(LateralZone(Interval(0.0, 1.0), 0.06),),
    )

    assert plan.cross_track_limit_at(0.5, 0.118) == 0.06
    assert plan.cross_track_limit_at(1.5, 0.118) == 0.118
    assert PlannedPath(path=_corner_path(), cruise_speed_m_s=0.1, max_cross_track_m=0.04).cross_track_limit_at(
        1.5, 0.118
    ) == pytest.approx(0.04)
