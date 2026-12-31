from __future__ import annotations

from dataclasses import dataclass, fields
from enum import Enum

from payload.domain.body_velocity import BodyVelocity
from payload.domain.motion.geometry import Vec2, require_finite, wrap_angle
from payload.domain.motion.path import PlannedPath, Projection
from payload.domain.motion.uncertainty import PositionUncertainty
from payload.domain.motion.zone import SafeZone
from shared.contracts.messages import FailureReason

_MAX_STEP_S = 0.5


@dataclass(frozen=True, slots=True)
class PositionFix:
    """
    A filtered position in the plane frame, with its uncertainty and the time it was valid.

    The timestamp is in the time base of the caller of `step` and is what decides freshness: an older
    fix than the last one used is refused, whatever its sequence number or arrival order.
    """

    position: Vec2
    uncertainty: PositionUncertainty
    timestamp_s: float

    def __post_init__(self) -> None:
        require_finite(timestamp_s=self.timestamp_s)


class MotionMode(Enum):
    """
    ARRIVED is final for the transit to the gate and for parking. The entry under the plane never
    ends in ARRIVED: it succeeds only on CONTACT, reported by the caller, and without one it ends
    in a FAILED decision ("contact_not_detected").
    """

    CLOSED_LOOP = "closed_loop"
    HOLDING = "holding"
    ARRIVED = "arrived"
    CONTACT = "contact"
    FAILED = "failed"


@dataclass(frozen=True, slots=True)
class MotionDecision:
    """
    What the payload should do for the next control period.

    Progress is the furthest point reached. Remaining distance is based on the
    latest accepted projection and can increase when a position is corrected.
    """

    velocity: BodyVelocity
    mode: MotionMode
    progress_m: float
    remaining_m: float
    cross_track_m: float | None = None
    hold_reason: str | None = None
    failure: FailureReason | None = None


@dataclass(frozen=True, slots=True)
class FollowerConfig:
    """
    Limits of the path follower.

    Values marked "document" come from the trajectory strategy document; the others are choices
    that the hardware tests should confirm.
    """

    position_gain_per_s: float = 1.0  # document
    yaw_gain_per_s: float = 1.0
    max_yaw_rate_rad_s: float = 0.3
    degraded_speed_m_s: float = 0.05  # document
    hard_cross_track_m: float = 0.118  # document: room left beside the plane disc
    soft_cross_track_fraction: float = 0.5
    sigma_factor: float = 3.0
    fix_timeout_s: float = 0.3  # document
    hold_timeout_s: float = 2.0  # document
    hold_decay: float = 0.25  # share of the real time that a usable position takes off the hold counter
    future_tolerance_s: float = 0.02  # clock difference accepted between the fix and the caller
    arrival_timeout_s: float = 10.0
    arrival_max_sigma_m: float = 0.015
    zone_margin_m: float = 0.03  # zone limits are known to about the arrival tolerance
    # Hypothesis: about 1.7 times a nominal entry (11 s with the allowed overshoot). The value is for
    # the state machine and the mechanics to set once the first attempts show what a slow entry looks like.
    entry_budget_s: float = 20.0
    # Hypothesis: time that a command lasts before the next position can correct it. To be set from
    # the real control rate and its latency.
    control_period_s: float = 0.05
    # Includes the estimated heading error bound. Tune against the latch geometry.
    arrival_yaw_tolerance_rad: float = 0.10

    def __post_init__(self) -> None:
        for field in fields(self):
            value = getattr(self, field.name)
            require_finite(**{field.name: value})
            if value <= 0.0:
                raise ValueError(f"{field.name} must be positive")
        if self.soft_cross_track_fraction > 1.0:
            raise ValueError("soft_cross_track_fraction must not exceed 1")
        if self.hold_decay > 1.0:
            raise ValueError("hold_decay must not exceed 1")


@dataclass(frozen=True, slots=True)
class _Limits:
    """
    Lateral limits that apply to one path, from the room beside it.

    The payload stops when the lateral reach of the position error (bias bound plus 3 sigma) no
    longer fits in the room beside the path, counting how far the estimate already is from the
    path, and keeps its full speed only while that reach fits in half of the room.
    """

    hard_m: float
    soft_m: float


class PathFollower:
    """
    Turn a filtered position, its uncertainty and the heading into a body velocity along a planned path.

    The position should already be filtered: the arrival test holds a tolerance for a whole second
    and asks for a sigma of 1.5 cm or less, which raw ranging noise may not allow.
    The payload moves along the path tangent and corrects
    its lateral error with a proportional term, so it does not cut curves or corners as a chase of a
    point ahead on the path would. Speed drops when the lateral uncertainty grows and the payload
    stops when it no longer fits in the room beside the path. It never moves without a usable
    position: when beacons are hidden the fusion keeps estimating the position with a growing
    uncertainty, and that uncertainty alone decides.
    """

    def __init__(self, plan: PlannedPath, config: FollowerConfig | None = None, zone: SafeZone | None = None) -> None:
        self._plan = plan
        self._zone = zone
        self._config = config or FollowerConfig()
        self._progress_m = 0.0
        self._remaining_m = plan.path.length_m
        self._last_time_s: float | None = None
        self._held_s = 0.0
        self._arrival_since_s: float | None = None
        self._at_end_since_s: float | None = None
        self._finished: tuple[MotionMode, FailureReason | None] | None = None
        self._started_s: float | None = None
        self._last_fix_s: float | None = None

    @property
    def finished(self) -> bool:
        return self._finished is not None

    def step(
        self,
        now_s: float,
        yaw_rad: float,
        fix: PositionFix | None,
        contact: bool = False,
        *,
        yaw_error_rad: float = 0.0,
    ) -> MotionDecision:
        """
        Decide the velocity for the next control period. What the caller must provide:

        - `now_s`: the current time in seconds, on the same clock as the fix timestamps.
        - `yaw_rad`: the heading of the payload in the plane frame, counter-clockwise from the plane x axis.
        - `yaw_error_rad`: uncertainty bound on that heading, including any known bias.
        - `fix`: the filtered position in the plane frame (meters) with its covariance in that frame,
          at one standard deviation and not underestimated, or None when there is none.
        - `contact`: True as soon as the payload touches what it was sent to reach (the latch). It is
          a success (CONTACT) only on a path that ends on contact, the entry. On any other path it
          stops the payload at once and fails with "unexpected_contact".
        """
        require_finite(now_s=now_s, yaw_rad=yaw_rad, yaw_error_rad=yaw_error_rad)
        if yaw_error_rad < 0:
            raise ValueError("yaw_error_rad must not be negative")
        if self._finished is not None:
            return self._stopped(*self._finished)
        if self._started_s is None:
            self._started_s = now_s
        if contact:
            if self._plan.ends_on_contact:
                return self._finish(MotionMode.CONTACT, None)
            return self._fail("unexpected_contact", "Something was touched on a path that does not end on contact.")
        if self._plan.ends_on_contact and now_s - self._started_s > self._config.entry_budget_s:
            return self._fail("entry_budget_exceeded", "The entry did not end in time.")
        elapsed_s = 0.0 if self._last_time_s is None else max(now_s - self._last_time_s, 0.0)
        self._last_time_s = now_s
        if elapsed_s > self._config.fix_timeout_s:
            # Nothing was seen for longer than a position stays fresh: the arrival must be held again from now.
            self._arrival_since_s = None

        problem = self._fix_problem(now_s, fix)
        if problem is not None:
            return self._hold(elapsed_s, problem)
        assert fix is not None
        projection = self._plan.project(fix.position, self._progress_m)
        tangent = projection.tangent
        limits = self._limits_at(projection.progress_m)
        lateral_reach_m = fix.uncertainty.reach_along(tangent.left_normal(), self._config.sigma_factor)
        if self._reach_does_not_fit(projection.cross_track_m, lateral_reach_m, limits):
            return self._hold(elapsed_s, "uncertain_position")
        if self._outside_the_zone(fix, projection.progress_m):
            return self._fail("outside_safe_zone", "The payload is outside the safe zone.")
        return self._follow(now_s, yaw_rad, yaw_error_rad, fix, projection, lateral_reach_m, elapsed_s, limits)

    def _limits_at(self, progress_m: float) -> _Limits:
        hard_m = self._plan.cross_track_limit_at(progress_m, self._config.hard_cross_track_m)
        return _Limits(hard_m=hard_m, soft_m=hard_m * self._config.soft_cross_track_fraction)

    @staticmethod
    def _reach_does_not_fit(cross_track_m: float, lateral_reach_m: float, limits: _Limits) -> bool:
        """
        The estimate is off the path and the true position may be further, by the reach of its error.

        Past the limit with a reach that fits, the estimate is trusted enough to fail on `off_path`
        in `_follow`; a reach that does not fit in the room says the estimate cannot be trusted, so
        the payload waits instead of failing on it.
        """
        off_path_m = abs(cross_track_m)
        return lateral_reach_m > limits.hard_m or (off_path_m < limits.hard_m < off_path_m + lateral_reach_m)

    def _outside_the_zone(self, fix: PositionFix, progress_m: float) -> bool:
        """
        Outside the safe zone, except on the leg that brings a payload that started just outside back in.

        On that leg the position may be outside by the plan's tolerance plus what the position error
        allows, so that noise on a start at the tolerance does not stop the payload on the way back.
        """
        if self._zone is None:
            return False
        clearance_m = self._zone.clearance_m(fix.position)
        if clearance_m >= 0.0:
            return False
        on_return_leg = self._plan.return_leg_m > 0.0 and max(self._progress_m, progress_m) <= self._plan.return_leg_m
        allowed_m = self._plan.outside_tolerance_m + self._config.sigma_factor * fix.uncertainty.worst_std()
        return not (on_return_leg and clearance_m >= -allowed_m)

    def _kept_inside(self, command: Vec2, fix: PositionFix, now_s: float) -> Vec2:
        """Remove the part of the command that points towards an edge that the position error could reach."""
        if self._zone is None:
            return command
        period_s = self._config.control_period_s
        # A delayed or repeated fix still describes the chassis at its timestamp. Reserve
        # the distance that earlier commands could have spent since then, in any direction.
        travel_m = self._plan.cruise_speed_m_s * max(0.0, now_s - fix.timestamp_s)
        for _ in range(2):
            for half_plane in self._zone.half_planes:
                reach_m = fix.uncertainty.reach_along(half_plane.normal, self._config.sigma_factor)
                outward = command.dot(half_plane.normal)
                # The command lasts until the next position, so the edge must still be out of reach after it.
                if outward > 0.0 and half_plane.clearance_m(fix.position) - outward * period_s < reach_m + travel_m:
                    command = command - half_plane.normal * outward
        return command

    def _fix_problem(self, now_s: float, fix: PositionFix | None) -> str | None:
        if fix is None or now_s - fix.timestamp_s > self._config.fix_timeout_s:
            return "position_lost"
        if fix.timestamp_s - now_s > self._config.future_tolerance_s:
            return "position_from_the_future"
        # Freshness comes from the timestamp, never from arrival order: a delayed older fix must not
        # pull the estimate back in time. The same fix sent again is accepted until it is too old.
        if self._last_fix_s is not None and fix.timestamp_s < self._last_fix_s:
            return "position_out_of_order"
        self._last_fix_s = fix.timestamp_s
        return None

    def _follow(
        self,
        now_s: float,
        yaw_rad: float,
        yaw_error_rad: float,
        fix: PositionFix,
        projection: Projection,
        lateral_reach_m: float,
        elapsed_s: float,
        limits: _Limits,
    ) -> MotionDecision:
        config, plan = self._config, self._plan
        cross_track_m, tangent = projection.cross_track_m, projection.tangent
        self._progress_m = max(self._progress_m, projection.progress_m)
        self._remaining_m = plan.path.length_m - projection.progress_m

        if abs(cross_track_m) >= limits.hard_m:
            return self._fail("off_path", "The payload is too far from its path.")

        end = plan.path.end
        remaining_m = self._remaining_m
        if remaining_m <= 1e-9:
            remaining_m = (end - fix.position).dot(tangent)
        if plan.max_overshoot_m is not None:
            overshoot_m = (fix.position - end).dot(plan.path.tangent_at(plan.path.length_m))
            if overshoot_m > plan.max_overshoot_m:
                if plan.ends_on_contact:
                    return self._fail("contact_not_detected", "The end of the path was passed without any contact.")
                return self._fail("overshoot", "The payload went beyond the end of its path.")
        if not plan.ends_on_contact:
            arrival = self._arrival(now_s, fix, yaw_rad, yaw_error_rad)
            if arrival is not None:
                return arrival

        speed = self._speed_limit(projection, fix, now_s)
        if lateral_reach_m > limits.soft_m or abs(cross_track_m) > limits.soft_m:
            speed = min(speed, config.degraded_speed_m_s)
        along_track = min(speed, max(-speed, config.position_gain_per_s * remaining_m))
        if plan.ends_on_contact:
            along_track = speed  # keep pushing: only a contact, or the overshoot limit, ends this path
        command = tangent * along_track + tangent.left_normal() * (-config.position_gain_per_s * cross_track_m)
        if command.norm() > speed:
            command = command.normalized() * speed
        safe_command = self._kept_inside(command, fix, now_s)
        # Clipping the whole forward component can leave a tiny lateral correction.
        # Neither that nor a zero command can take us to a target beyond the margin.
        if safe_command != command and (
            plan.ends_on_contact or fix.position.distance_to(end) > plan.arrival_tolerance_m
        ):
            if safe_command.norm() < 1e-9 or (along_track != 0.0 and along_track * safe_command.dot(tangent) <= 0.0):
                return self._hold(elapsed_s, "zone_blocked")
        self._held_s = max(0.0, self._held_s - config.hold_decay * min(elapsed_s, _MAX_STEP_S))
        return self._decision(MotionMode.CLOSED_LOOP, safe_command, yaw_rad, cross_track_m)

    def _arrival(self, now_s: float, fix: PositionFix, yaw_rad: float, yaw_error_rad: float) -> MotionDecision | None:
        """
        Arrival at the end of a path that does not end on contact: a certain position close to the end, held a while.

        The time spent around the end is counted from the first time the position is within twice the
        tolerance, and only reset when it goes beyond four times the tolerance, so that noise at the
        edge of the tolerance cannot keep the payload waiting for ever: the arrival is confirmed, or
        it ends in a failure after the arrival timeout.
        """
        plan, config = self._plan, self._config
        distance_m = fix.position.distance_to(plan.path.end)
        if distance_m > 4.0 * plan.arrival_tolerance_m:
            self._at_end_since_s = None
        elif self._at_end_since_s is None and distance_m <= 2.0 * plan.arrival_tolerance_m:
            self._at_end_since_s = now_s
        aligned = plan.yaw_rad is None or (
            abs(wrap_angle(plan.yaw_rad - yaw_rad)) + yaw_error_rad <= config.arrival_yaw_tolerance_rad
        )
        if (
            aligned
            and distance_m <= plan.arrival_tolerance_m
            and fix.uncertainty.worst_std() <= config.arrival_max_sigma_m
        ):
            if self._arrival_since_s is None:
                self._arrival_since_s = now_s
            if now_s - self._arrival_since_s >= plan.arrival_hold_s:
                return self._arrived()
        else:
            self._arrival_since_s = None
        if self._at_end_since_s is not None and now_s - self._at_end_since_s >= config.arrival_timeout_s:
            return self._fail(
                "arrival_not_confirmed",
                "The required position, precision and heading were not held in time.",
            )
        return None

    def _decision(
        self, mode: MotionMode, plane_velocity: Vec2, yaw_rad: float, cross_track_m: float | None
    ) -> MotionDecision:
        body = plane_velocity.rotated(-yaw_rad)
        yaw_rate = 0.0
        if self._plan.yaw_rad is not None:
            limit = self._config.max_yaw_rate_rad_s
            yaw_rate = min(max(self._config.yaw_gain_per_s * wrap_angle(self._plan.yaw_rad - yaw_rad), -limit), limit)
        return MotionDecision(
            velocity=BodyVelocity(body.x, body.y, yaw_rate),
            mode=mode,
            progress_m=self._progress_m,
            remaining_m=self._remaining_m,
            cross_track_m=cross_track_m,
        )

    def _speed_limit(self, projection: Projection, fix: PositionFix, now_s: float) -> float:
        """Keep the slowest limit compatible with the fix, including before a correction arrives."""
        cfg = self._config
        reach = fix.uncertainty.reach_along(projection.tangent, cfg.sigma_factor)
        reach += self._plan.cruise_speed_m_s * max(0.0, now_s - fix.timestamp_s)
        behind = max(0.0, projection.progress_m - reach)
        ahead = max(
            self._progress_m + cfg.zone_margin_m,
            projection.progress_m + reach + self._plan.cruise_speed_m_s * cfg.control_period_s,
        )
        return self._plan.speed_limit_between(behind, min(ahead, self._plan.path.length_m))

    def _hold(self, step_s: float, reason: str) -> MotionDecision:
        self._arrival_since_s = None
        self._held_s += step_s
        if self._held_s >= self._config.hold_timeout_s:
            if reason == "zone_blocked":
                return self._fail(reason, "Not enough clearance to make progress within the safe zone.")
            return self._fail("position_lost", "No usable position for too long.")
        return self._stopped(MotionMode.HOLDING, None, hold_reason=reason)

    def _finish(self, mode: MotionMode, failure: FailureReason | None) -> MotionDecision:
        self._finished = (mode, failure)
        return self._stopped(*self._finished)

    def _arrived(self) -> MotionDecision:
        self._finished = (MotionMode.ARRIVED, None)
        return self._stopped(*self._finished)

    def _fail(self, code: str, message: str) -> MotionDecision:
        self._finished = (MotionMode.FAILED, FailureReason(code=code, message=message))
        return self._stopped(*self._finished)

    def _stopped(
        self, mode: MotionMode, failure: FailureReason | None, hold_reason: str | None = None
    ) -> MotionDecision:
        return MotionDecision(
            velocity=BodyVelocity(0.0, 0.0, 0.0),
            mode=mode,
            progress_m=self._progress_m,
            remaining_m=self._remaining_m,
            hold_reason=hold_reason,
            failure=failure,
        )
