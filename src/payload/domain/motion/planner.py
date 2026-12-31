from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass
from itertools import pairwise

from payload.domain.motion.geometry import Vec2, require_finite
from payload.domain.motion.path import Interval, LateralZone, Path, PlannedPath, SpeedZone
from payload.domain.motion.zone import SafeZone

_SAMPLE_STEP_M = 0.005
_ON_BOUNDARY_TOLERANCE_M = 1e-6
_INWARD_EXTRA_M = 0.002  # so that the end of the inward leg really meets the margin


class PlanningError(Exception):
    """
    No acceptable path exists for the request.
    """

    def __init__(self, code: str, message: str) -> None:
        super().__init__(message)
        self.code = code
        self.message = message


@dataclass(frozen=True, slots=True)
class Disc:
    """
    The area around the plane that the payload centre must stay out of, in the plane frame.
    """

    center: Vec2
    radius_m: float

    def __post_init__(self) -> None:
        require_finite(radius_m=self.radius_m)
        if self.radius_m <= 0.0:
            raise ValueError("disc radius must be positive")

    def clearance_m(self, point: Vec2) -> float:
        """Distance from the point to the disc boundary, negative inside."""
        return point.distance_to(self.center) - self.radius_m


@dataclass(frozen=True, slots=True)
class DockingGeometry:
    """
    The fixed geometry of the rear entry under the plane, in the plane frame.

    Provisional values taken from the trajectory strategy document. The pickup point is not
    defined in the repository yet, and `entry_yaw_rad` has to be set from the payload shape so
    that the narrow width (0.156 m) faces the sides during the entry. `entry_capture_m` is how far
    off the axis the funnel can still catch the payload.
    """

    disc: Disc = Disc(Vec2(-0.074, 0.0), 0.56)
    gate_x_m: float = -0.576
    pickup_x_m: float = -0.137
    entry_fast_until_x_m: float = -0.30
    entry_yaw_rad: float = 0.0
    transit_speed_m_s: float = 0.10
    approach_speed_m_s: float = 0.05
    approach_distance_m: float = 0.15
    entry_fast_speed_m_s: float = 0.05
    entry_slow_speed_m_s: float = 0.03
    entry_capture_m: float = 0.06
    entry_max_overshoot_m: float = 0.03  # provisional: depends on the latch, to set after the hardware tests
    edge_margin_m: float = 0.05  # provisional: clearance kept from the safe zone edge, to set after the hardware tests
    payload_separation_m: float = 0.408  # document: 2 x 0.104 + 0.20, between the centres of two payloads
    start_outside_tolerance_m: float = 0.05  # provisional: how far outside the zone a start is still brought back in

    @property
    def arc_end(self) -> Vec2:
        """Where the transit reaches the rear axis, on the boundary of the disc."""
        return Vec2(self.disc.center.x - self.disc.radius_m, self.disc.center.y)

    @property
    def gate(self) -> Vec2:
        return Vec2(self.gate_x_m, 0.0)

    @property
    def pickup(self) -> Vec2:
        return Vec2(self.pickup_x_m, 0.0)


@dataclass(frozen=True, slots=True)
class DockingPlan:
    """
    The two legs of a docking: the transit to the rear gate, then the entry to the pickup point.

    The caller stops at the gate, waits for the plane to validate it, and only then starts the entry.
    """

    to_gate: PlannedPath
    entry: PlannedPath


def _line_points(start: Vec2, end: Vec2) -> list[Vec2]:
    count = max(1, math.ceil(start.distance_to(end) / _SAMPLE_STEP_M))
    return [start + (end - start) * (index / count) for index in range(count + 1)]


def _arc_points(center: Vec2, radius_m: float, start_angle: float, sweep: float) -> list[Vec2]:
    """Intersections of successive tangents, keeping the entire polyline outside the disc."""
    count = max(1, math.ceil(abs(sweep) * radius_m / _SAMPLE_STEP_M), math.ceil(abs(sweep) / (math.pi / 2)))
    step = sweep / count
    outer_radius = radius_m / math.cos(step / 2)
    angles = (start_angle + step * (index + 0.5) for index in range(count))
    return [center + Vec2(math.cos(angle), math.sin(angle)) * outer_radius for angle in angles]


def _tangent_angle(center: Vec2, radius_m: float, point: Vec2) -> tuple[float, float]:
    """Polar angle of the point seen from the centre, and the angle between it and its tangent points."""
    offset = point - center
    distance = offset.norm()
    return math.atan2(offset.y, offset.x), math.acos(min(1.0, radius_m / distance))


def _around_disc(start: Vec2, goal: Vec2, disc: Disc, counter_clockwise: bool) -> list[Vec2]:
    """Tangent, arc, tangent from start to goal, going around the disc in the given sense."""
    start_angle, start_offset = _tangent_angle(disc.center, disc.radius_m, start)
    goal_angle, goal_offset = _tangent_angle(disc.center, disc.radius_m, goal)
    if counter_clockwise:
        leave_angle = start_angle + start_offset
        join_angle = goal_angle - goal_offset
        sweep = (join_angle - leave_angle) % (2.0 * math.pi)
    else:
        leave_angle = start_angle - start_offset
        join_angle = goal_angle + goal_offset
        sweep = -((leave_angle - join_angle) % (2.0 * math.pi))
    leave = disc.center + Vec2(math.cos(leave_angle), math.sin(leave_angle)) * disc.radius_m
    join = disc.center + Vec2(math.cos(join_angle), math.sin(join_angle)) * disc.radius_m
    arc = _arc_points(disc.center, disc.radius_m, leave_angle, sweep)
    return _line_points(start, leave) + arc + _line_points(join, goal)


def _segment_clears_disc(start: Vec2, end: Vec2, disc: Disc) -> bool:
    segment = end - start
    length_sq = segment.dot(segment)
    fraction = 0.0 if length_sq == 0.0 else min(max((disc.center - start).dot(segment) / length_sq, 0.0), 1.0)
    return disc.clearance_m(start + segment * fraction) >= -_ON_BOUNDARY_TOLERANCE_M


def _keeps_away(points: Sequence[Vec2], other: Vec2 | None, separation_m: float) -> bool:
    if other is None or separation_m == 0.0:
        return True
    exclusion = Disc(other, separation_m)
    return all(_segment_clears_disc(a, b, exclusion) for a, b in pairwise(points))


def plan_around_disc(
    start: Vec2,
    goal: Vec2,
    disc: Disc,
    zone: SafeZone | None = None,
    edge_margin_m: float = 0.0,
    other_payload: Vec2 | None = None,
    separation_m: float = 0.0,
) -> Path:
    """
    Shortest path from start to goal that stays out of the disc and inside the safe zone.

    The candidates are the straight line when it clears the disc, and the tangent, arc, tangent
    path in both senses. A candidate that gets closer to the edge of the safe zone than
    `edge_margin_m` is dropped, which is how the choice of the side around the plane follows the
    edge of the DLZ. The start and the goal must themselves keep that margin. Another payload
    standing on the DLZ is a second obstacle: a candidate that comes closer than `separation_m`
    (between centres) is dropped too. If the line is blocked by either obstacle, both directions
    around the plane are tried. If neither works, the plane must choose another waiting position.
    """
    if start.distance_to(goal) < _ON_BOUNDARY_TOLERANCE_M:
        raise PlanningError("start_equals_goal", "The start and the goal are the same point.")
    return Path(_transit_points(start, goal, disc, zone, edge_margin_m, other_payload, separation_m))


def _transit_points(
    start: Vec2,
    goal: Vec2,
    disc: Disc,
    zone: SafeZone | None,
    edge_margin_m: float,
    other_payload: Vec2 | None,
    separation_m: float,
) -> list[Vec2]:
    """A transit can have zero length when a longer path already starts or ends at the rear axis."""
    require_finite(edge_margin_m=edge_margin_m, separation_m=separation_m)
    if edge_margin_m < 0.0 or separation_m < 0.0:
        raise ValueError("edge_margin_m and separation_m must not be negative")
    if disc.clearance_m(start) < -_ON_BOUNDARY_TOLERANCE_M:
        raise PlanningError("start_inside_keep_out", "The start point is inside the keep-out disc.")
    if disc.clearance_m(goal) < -_ON_BOUNDARY_TOLERANCE_M:
        raise PlanningError("goal_inside_keep_out", "The goal point is inside the keep-out disc.")
    if zone is not None and zone.clearance_m(start) < 0.0:
        raise PlanningError("start_outside_safe_zone", "The start point is outside the safe zone.")
    if zone is not None and zone.clearance_m(start) < edge_margin_m - _ON_BOUNDARY_TOLERANCE_M:
        raise PlanningError("start_too_close_to_edge", "The start point is too close to the safe zone edge.")
    if zone is not None and zone.clearance_m(goal) < 0.0:
        raise PlanningError("goal_outside_safe_zone", "The goal point is outside the safe zone.")
    if zone is not None and zone.clearance_m(goal) < edge_margin_m - _ON_BOUNDARY_TOLERANCE_M:
        raise PlanningError("goal_too_close_to_edge", "The goal point is too close to the safe zone edge.")

    for name, point in (("start", start), ("goal", goal)):
        if other_payload is not None and point.distance_to(other_payload) < separation_m - _ON_BOUNDARY_TOLERANCE_M:
            raise PlanningError("other_payload_in_the_way", f"The {name} point is too close to the other payload.")

    # Both endpoints satisfy the convex zone constraint. A clear line is always shortest.
    blocked_by_payload = False
    if _segment_clears_disc(start, goal, disc):
        if _keeps_away((start, goal), other_payload, separation_m):
            return _line_points(start, goal)
        blocked_by_payload = True

    candidates = []
    for counter_clockwise in (True, False):
        points = _around_disc(start, goal, disc, counter_clockwise)
        if zone is not None and any(zone.clearance_m(p) < edge_margin_m - _ON_BOUNDARY_TOLERANCE_M for p in points):
            continue
        if not _keeps_away(points, other_payload, separation_m):
            blocked_by_payload = True
            continue
        candidates.append(points)
    if not candidates:
        if blocked_by_payload:
            raise PlanningError("other_payload_in_the_way", "The other payload blocks every path around the plane.")
        raise PlanningError("no_free_path", "No path around the plane stays inside the safe zone.")
    return min(candidates, key=lambda points: sum(a.distance_to(b) for a, b in pairwise(points)))


def _final_approach_zone(path: Path, geometry: DockingGeometry) -> tuple[SpeedZone, ...]:
    start = max(0.0, path.length_m - geometry.approach_distance_m)
    return (SpeedZone(Interval(start, path.length_m), geometry.approach_speed_m_s),)


def _inward_leg(start: Vec2, zone: SafeZone, edge_margin_m: float, tolerance_m: float) -> list[Vec2]:
    """
    The straight leg that brings a start that is outside the safe zone, or too close to its edge, in.

    It goes straight inward, away from the edges that are too close, until the margin is met. The
    start may be outside the zone by at most the tolerance: beyond that, the position is no longer
    trusted to be that of a payload that landed correctly.
    """
    clearance_m = zone.clearance_m(start)
    if clearance_m < -tolerance_m:
        raise PlanningError("start_outside_safe_zone", "The start point is outside the safe zone.")
    close = [half_plane for half_plane in zone.half_planes if half_plane.clearance_m(start) < edge_margin_m]
    if not close:
        return [start]
    outward = Vec2(sum(h.normal.x for h in close), sum(h.normal.y for h in close))
    inward = (outward * -1.0).normalized()
    distance_m = max((edge_margin_m - h.clearance_m(start) + _INWARD_EXTRA_M) / -h.normal.dot(inward) for h in close)
    return _line_points(start, start + inward * distance_m)


def plan_dock(
    start: Vec2,
    geometry: DockingGeometry,
    zone: SafeZone | None = None,
    edge_margin_m: float | None = None,
    other_payload: Vec2 | None = None,
) -> DockingPlan:
    """
    Plan the docking of the payload that waits at `start`.

    The whole rear entry from the end of the arc through the gate to the pickup point must
    keep the safe zone margin (`edge_margin_m`, else the geometry's).
    A start that is outside the zone by no more than the start tolerance, or inside but too close
    to its edge, begins with a short slow leg straight inward (the plan's return leg), then the
    path is planned from where that leg ends. `other_payload` is the position of the payload that
    stays on the DLZ: the whole way to the pickup point keeps `payload_separation_m` from it.
    """
    margin_m = geometry.edge_margin_m if edge_margin_m is None else edge_margin_m
    # The safe zone is convex, so the endpoints suffice for each straight leg.
    for name, point in (("arc end", geometry.arc_end), ("gate", geometry.gate), ("pickup point", geometry.pickup)):
        if zone is not None and zone.clearance_m(point) < margin_m:
            raise PlanningError(
                "rear_entry_outside_safe_zone", f"The {name} of the rear entry is too close to the safe zone edge."
            )

    leg = [start]
    if zone is not None:
        leg = _inward_leg(start, zone, margin_m, geometry.start_outside_tolerance_m)
        if len(leg) > 1 and not _segment_clears_disc(start, leg[-1], geometry.disc):
            raise PlanningError("return_leg_inside_keep_out", "The return leg enters the keep-out disc.")
    transit = _transit_points(
        leg[-1], geometry.arc_end, geometry.disc, zone, margin_m, other_payload, geometry.payload_separation_m
    )
    for segment in ((start, leg[-1]), (geometry.arc_end, geometry.gate, geometry.pickup)):
        if not _keeps_away(segment, other_payload, geometry.payload_separation_m):
            raise PlanningError("other_payload_in_the_way", "The other payload is too close to the way in.")
    leg_length_m = Path(leg).length_m if len(leg) > 1 else 0.0
    to_gate_path = Path(leg[:-1] + transit + _line_points(geometry.arc_end, geometry.gate)[1:])
    entry_path = Path(_line_points(geometry.gate, geometry.pickup))
    speed_zones = list(_final_approach_zone(to_gate_path, geometry))
    if leg_length_m > 0.0:
        speed_zones.append(SpeedZone(Interval(0.0, leg_length_m), geometry.approach_speed_m_s))
    to_gate = PlannedPath(
        path=to_gate_path,
        cruise_speed_m_s=geometry.transit_speed_m_s,
        speed_zones=tuple(speed_zones),
        yaw_rad=geometry.entry_yaw_rad,
        return_leg_m=leg_length_m,
        outside_tolerance_m=geometry.start_outside_tolerance_m if leg_length_m > 0.0 else 0.0,
    )

    slow_from = min(max(geometry.entry_fast_until_x_m - geometry.gate_x_m, 0.0), entry_path.length_m)
    entry = PlannedPath(
        path=entry_path,
        cruise_speed_m_s=geometry.entry_fast_speed_m_s,
        speed_zones=(SpeedZone(Interval(slow_from, entry_path.length_m), geometry.entry_slow_speed_m_s),),
        yaw_rad=geometry.entry_yaw_rad,
        max_cross_track_m=geometry.entry_capture_m,
        max_overshoot_m=geometry.entry_max_overshoot_m,
        ends_on_contact=True,
    )
    return DockingPlan(to_gate=to_gate, entry=entry)


def plan_park(
    deposit: Vec2,
    target: Vec2,
    geometry: DockingGeometry,
    zone: SafeZone | None = None,
    edge_margin_m: float | None = None,
    other_payload: Vec2 | None = None,
) -> PlannedPath:
    """
    Plan the way out of a payload that was just released under the plane, to a parking point.

    It leaves backwards along the plane axis, the reverse of the entry, then goes around the disc
    to the target. This exit is an assumption: the strategy document does not describe it.

    What this plan asks of the fusion that gives the position: no beacon is visible under the
    plane, and the room beside the path on the exit leg is limited to the funnel (60 mm). The follower
    stops when the lateral offset plus the lateral reach of the error (bias bound plus three sigmas)
    no longer fits in that room. Without bias and on the path this allows a sigma of 2 cm; a bias or
    an offset takes its share, so the allowed sigma is smaller. At the release, the fusion must
    start from the known position of the latch with a sigma of 1 cm or less, and keep a sigma of
    2 cm or less until x = -0.30 m. Otherwise the payload holds, then fails after 2 s
    ("position_lost") without having moved. The bias also widens the distance that the follower
    keeps from the safe zone edge.
    """
    if abs(deposit.y) > 1e-6 or deposit.x < geometry.arc_end.x:
        raise PlanningError(
            "deposit_not_on_axis", "The release point must be on the plane axis, in front of the arc end."
        )
    if deposit.distance_to(target) < _ON_BOUNDARY_TOLERANCE_M:
        raise PlanningError("start_equals_goal", "The release point and the parking target are the same point.")
    margin_m = geometry.edge_margin_m if edge_margin_m is None else edge_margin_m
    if zone is not None and min(zone.clearance_m(deposit), zone.clearance_m(geometry.arc_end)) < margin_m:
        raise PlanningError("rear_exit_outside_safe_zone", "The rear exit is too close to the safe zone edge.")
    exit_leg = _line_points(deposit, geometry.arc_end)
    exit_leg_length_m = deposit.x - geometry.arc_end.x
    gate_distance_m = min(exit_leg_length_m, max(0.0, deposit.x - geometry.gate.x))
    onward = _transit_points(
        geometry.arc_end, target, geometry.disc, zone, margin_m, other_payload, geometry.payload_separation_m
    )
    if not _keeps_away((deposit, geometry.arc_end), other_payload, geometry.payload_separation_m):
        raise PlanningError("other_payload_in_the_way", "The other payload is too close to the way out.")
    path = Path(exit_leg + onward[1:])
    zones = list(_final_approach_zone(path, geometry))
    if deposit.x > geometry.entry_fast_until_x_m:
        under_plane = Interval(0.0, deposit.x - geometry.entry_fast_until_x_m)
        zones.append(SpeedZone(under_plane, geometry.entry_slow_speed_m_s))
    return PlannedPath(
        path=path,
        cruise_speed_m_s=geometry.transit_speed_m_s,
        speed_zones=tuple(zones),
        lateral_zones=(LateralZone(Interval(0.0, exit_leg_length_m), geometry.entry_capture_m, gate_distance_m),),
        yaw_rad=geometry.entry_yaw_rad,
    )
