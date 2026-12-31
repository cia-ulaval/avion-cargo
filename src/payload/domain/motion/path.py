from __future__ import annotations

import bisect
import math
from collections.abc import Sequence
from dataclasses import dataclass
from itertools import pairwise

from payload.domain.motion.geometry import Vec2, require_finite


@dataclass(frozen=True, slots=True)
class Interval:
    """
    A stretch of a path, as distances along it in meters.
    """

    start_m: float
    end_m: float

    def __post_init__(self) -> None:
        require_finite(start_m=self.start_m, end_m=self.end_m)
        if self.end_m < self.start_m:
            raise ValueError("interval end must not be before its start")

    def contains(self, distance_m: float) -> bool:
        return self.start_m <= distance_m <= self.end_m


@dataclass(frozen=True, slots=True)
class SpeedZone:
    """
    A stretch of a path with its own speed limit.
    """

    interval: Interval
    speed_m_s: float

    def __post_init__(self) -> None:
        require_finite(speed_m_s=self.speed_m_s)
        if self.speed_m_s <= 0.0:
            raise ValueError("speed limit must be positive")


@dataclass(frozen=True, slots=True)
class LateralZone:
    """
    A stretch of a path with its own limit on the lateral error, in meters.

    On a straight stretch, an optional turn_after_m marks a gate that must
    be crossed along the axis before a sparse fix can skip the turn.
    """

    interval: Interval
    max_cross_track_m: float
    turn_after_m: float | None = None

    def __post_init__(self) -> None:
        require_finite(max_cross_track_m=self.max_cross_track_m)
        if self.max_cross_track_m <= 0.0:
            raise ValueError("the lateral limit must be positive")
        if self.turn_after_m is not None:
            require_finite(turn_after_m=self.turn_after_m)
            if not self.interval.contains(self.turn_after_m):
                raise ValueError("the gate must be inside the lateral zone")


@dataclass(frozen=True, slots=True)
class Projection:
    """
    Where a point lands on a path, with the direction of the leg it lands on.
    """

    progress_m: float
    cross_track_m: float
    tangent: Vec2


class Path:
    """
    A planar polyline sampled finely enough to stand for lines and arcs.

    Cross-track error is positive when the point is to the left of the direction of travel.
    """

    def __init__(self, points: Sequence[Vec2]) -> None:
        kept: list[Vec2] = []
        for point in points:
            if not kept or point.distance_to(kept[-1]) > 1e-9:
                kept.append(point)
        if len(kept) < 2:
            raise ValueError("a path needs at least two distinct points")
        self._points = tuple(kept)
        cumulative = [0.0]
        for previous, current in pairwise(kept):
            cumulative.append(cumulative[-1] + previous.distance_to(current))
        self._cumulative = tuple(cumulative)

    @property
    def points(self) -> tuple[Vec2, ...]:
        return self._points

    @property
    def length_m(self) -> float:
        return self._cumulative[-1]

    @property
    def start(self) -> Vec2:
        return self._points[0]

    @property
    def end(self) -> Vec2:
        return self._points[-1]

    def _segment_index(self, distance_m: float) -> int:
        clamped = min(max(distance_m, 0.0), self.length_m)
        index = bisect.bisect_right(self._cumulative, clamped) - 1
        return min(max(index, 0), len(self._points) - 2)

    def point_at(self, distance_m: float) -> Vec2:
        clamped = min(max(distance_m, 0.0), self.length_m)
        index = self._segment_index(clamped)
        segment_length = self._cumulative[index + 1] - self._cumulative[index]
        fraction = (clamped - self._cumulative[index]) / segment_length
        start, end = self._points[index], self._points[index + 1]
        return start + (end - start) * fraction

    def tangent_at(self, distance_m: float) -> Vec2:
        index = self._segment_index(distance_m)
        return (self._points[index + 1] - self._points[index]).normalized()

    def project(self, point: Vec2, hint_m: float, back_m: float = 0.05, ahead_m: float = 0.5) -> Projection:
        """
        Closest point of the path to the given point, searched near a previous progress.

        A point equally close to two legs, as beyond the outside of a corner, takes the later leg, so that
        the payload goes on along the path and never straight on past a turn.
        """
        first = self._segment_index(hint_m - back_m)
        last = self._segment_index(hint_m + ahead_m)
        best: tuple[float, float, float, Vec2] | None = None  # distance, progress, offset from the line, direction
        # Search in reverse to prefer the later leg on a tie. When a correction
        # puts the nearest point at the lower edge of the window, keep looking
        # backwards until the projection is no longer clipped by that edge.
        for index in range(last, -1, -1):
            start, end = self._points[index], self._points[index + 1]
            segment = end - start
            length_sq = segment.dot(segment)
            fraction = min(max((point - start).dot(segment) / length_sq, 0.0), 1.0)
            closest = start + segment * fraction
            distance = point.distance_to(closest)
            if best is None or distance < best[0] - 1e-9:
                length = math.sqrt(length_sq)
                best = (
                    distance,
                    self._cumulative[index] + fraction * length,
                    segment.cross(point - start) / length,
                    segment * (1.0 / length),
                )
            if index <= first and best[1] > self._cumulative[index]:
                break
        assert best is not None
        return Projection(progress_m=best[1], cross_track_m=best[2], tangent=best[3])


@dataclass(frozen=True, slots=True)
class PlannedPath:
    """
    A path with how fast to follow it and where to arrive.

    There is no notion of blind stretch: the position comes from a fusion that keeps estimating
    it when beacons are hidden, and the follower only reads the uncertainty it announces.
    `max_cross_track_m` is the lateral error beyond which the path is given up, when it is not the
    follower's default, and `lateral_zones` give a tighter limit to a part of the path only (the
    stretch under the plane, whichever way it is driven). `max_overshoot_m` is how far beyond the end
    the payload may be before the path is given up. A path that `ends_on_contact` succeeds only when the
    caller reports a contact: reaching its end without one is a failure, never an arrival. The first `return_leg_m`
    of a path may start outside the safe zone, by at most `outside_tolerance_m`: it is the leg
    that brings a payload that started just outside back in.
    """

    path: Path
    cruise_speed_m_s: float
    speed_zones: tuple[SpeedZone, ...] = ()
    yaw_rad: float | None = None
    arrival_tolerance_m: float = 0.03
    arrival_hold_s: float = 1.0
    max_cross_track_m: float | None = None
    lateral_zones: tuple[LateralZone, ...] = ()
    max_overshoot_m: float | None = None
    ends_on_contact: bool = False
    return_leg_m: float = 0.0
    outside_tolerance_m: float = 0.0

    def __post_init__(self) -> None:
        require_finite(
            cruise_speed_m_s=self.cruise_speed_m_s,
            arrival_tolerance_m=self.arrival_tolerance_m,
            arrival_hold_s=self.arrival_hold_s,
        )
        if self.cruise_speed_m_s <= 0.0 or self.arrival_tolerance_m <= 0.0 or self.arrival_hold_s < 0.0:
            raise ValueError("speed and tolerance must be positive and the hold time not negative")
        if self.yaw_rad is not None:
            require_finite(yaw_rad=self.yaw_rad)
        if self.max_cross_track_m is not None:
            require_finite(max_cross_track_m=self.max_cross_track_m)
            if self.max_cross_track_m <= 0.0:
                raise ValueError("max_cross_track_m must be positive")
        require_finite(return_leg_m=self.return_leg_m, outside_tolerance_m=self.outside_tolerance_m)
        if self.return_leg_m < 0.0 or self.outside_tolerance_m < 0.0:
            raise ValueError("the return leg and its tolerance must not be negative")
        if self.max_overshoot_m is not None:
            require_finite(max_overshoot_m=self.max_overshoot_m)
            if self.max_overshoot_m < 0.0:
                raise ValueError("max_overshoot_m must not be negative")

    def cross_track_limit_at(self, distance_m: float, default_m: float) -> float:
        """Lateral error beyond which the path is given up here: the lowest limit that applies."""
        limits = [default_m if self.max_cross_track_m is None else self.max_cross_track_m]
        limits += [zone.max_cross_track_m for zone in self.lateral_zones if zone.interval.contains(distance_m)]
        return min(limits)

    def project(self, point: Vec2, hint_m: float) -> Projection:
        """Keep a straight, laterally constrained leg active until its exit is crossed.

        Near the end of the funnel a sideways error alone can make the next arc
        closer. Turning there would bypass the funnel's lateral limit.
        """
        projection = self.path.project(point, hint_m)
        for zone in self.lateral_zones:
            interval = zone.interval
            if not interval.contains(hint_m) or projection.progress_m <= interval.end_m:
                continue
            start = self.path.point_at(interval.start_m)
            end = self.path.point_at(interval.end_m)
            length_m = interval.end_m - interval.start_m
            if length_m <= 0.0 or not math.isclose(start.distance_to(end), length_m):
                continue
            tangent = (end - start) * (1.0 / length_m)
            offset = point - start
            along_m = offset.dot(tangent)
            cross_m = tangent.cross(offset)
            # A sparse fix may skip the corner. Only accept that after the
            # axial gate, when the next leg is clearly closer than this one.
            past_gate = zone.turn_after_m is None or interval.start_m + along_m > zone.turn_after_m
            on_next_leg = abs(cross_m) > abs(projection.cross_track_m) + zone.max_cross_track_m
            if along_m < length_m and not (past_gate and on_next_leg):
                return Projection(interval.start_m + max(0.0, along_m), cross_m, tangent)
        return projection

    def speed_limit_at(self, distance_m: float) -> float:
        return self.speed_limit_between(distance_m, distance_m)

    def speed_limit_between(self, start_m: float, end_m: float) -> float:
        """Lowest speed limit of the stretch between two distances along the path."""
        limit = self.cruise_speed_m_s
        for zone in self.speed_zones:
            if zone.interval.start_m <= end_m and zone.interval.end_m >= start_m:
                limit = min(limit, zone.speed_m_s)
        return limit
