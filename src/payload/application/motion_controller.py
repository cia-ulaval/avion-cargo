"""Closed-loop payload motion. Only this layer polls the published sensor estimate."""

from __future__ import annotations

import asyncio
import math
import time
from collections.abc import Awaitable, Callable
from typing import Protocol

from loguru import logger

from payload.application.motion_estimate import MotionEstimate, MotionEstimateReader
from payload.application.vehicle_control import MotionResult
from payload.domain.body_velocity import BodyVelocity
from payload.domain.motion.follower import FollowerConfig, MotionMode, PathFollower
from payload.domain.motion.geometry import Vec2, require_finite, wrap_angle
from payload.domain.motion.path import PlannedPath
from payload.domain.motion.planner import DockingGeometry, PlanningError, plan_around_disc, plan_dock, plan_park
from payload.domain.motion.zone import SafeZone
from shared.contracts.payload_planar_state import StateEstimateSource


class WheelDrive(Protocol):
    async def set_body_velocity(self, velocity: BodyVelocity) -> tuple[float, ...]: ...

    async def stop(self) -> None: ...


class MotionController:
    """Run one move at a time on a monotonic clock. The caller owns the wheel drive.

    The zone and any other parked payload are fixed for this intervention.
    Contact is the independent latch signal. Neither a timeout nor a pose can replace it.
    """

    def __init__(
        self,
        source: StateEstimateSource,
        wheels: WheelDrive,
        zone: SafeZone,
        *,
        contact: Callable[[], bool],
        other_payload: Vec2 | None = None,
        geometry: DockingGeometry = DockingGeometry(),
        config: FollowerConfig = FollowerConfig(),
        timeout_s: float = 90.0,
        max_yaw_error_rad: float = 0.35,
        clock: Callable[[], float] = time.monotonic,
        sleep: Callable[[float], Awaitable[None]] = asyncio.sleep,
    ) -> None:
        require_finite(timeout_s=timeout_s)
        if timeout_s <= 0 or not zone.half_planes:
            raise ValueError("control requires a positive timeout and a bounded work area")
        self._estimates = MotionEstimateReader(source, config, max_yaw_error_rad=max_yaw_error_rad)
        self._wheels = wheels
        self._contact = contact
        self._zone = zone
        self._other = other_payload
        self._geometry = geometry
        self._config = config
        self._timeout_s = timeout_s
        self._clock = clock
        self._sleep = sleep
        self._active = False
        self._writing = asyncio.Lock()
        self._stops = 0
        self._interrupted = False
        self._entry: PlannedPath | None = None

    async def move_to(self, target: Vec2) -> MotionResult:
        def transit(estimate: MotionEstimate) -> PlannedPath:
            g = self._geometry
            path = plan_around_disc(
                estimate.fix.position, target, g.disc, self._zone, g.edge_margin_m, self._other, g.payload_separation_m
            )
            return PlannedPath(path, g.transit_speed_m_s)

        return await self._run(transit)

    async def approach_gate(self) -> MotionResult:
        entry = None

        def approach(estimate: MotionEstimate) -> PlannedPath:
            nonlocal entry
            g, position = self._geometry, estimate.fix.position
            # The gate is deliberately inside the exclusion disc. After a stop
            # there, revalidate the axial leg and repeat the full arrival hold.
            at_gate = g.disc.clearance_m(position) < 0
            plan = plan_dock(g.arc_end if at_gate else position, g, self._zone, other_payload=self._other)
            if at_gate and position.distance_to(g.gate) > plan.to_gate.arrival_tolerance_m:
                raise PlanningError("start_inside_keep_out", "The chassis is inside the disc away from the gate.")
            entry = plan.entry
            return plan.to_gate

        result = await self._run(approach)
        if result.success:
            self._entry = entry
        return result

    async def enter_plane(self) -> MotionResult:
        entry = self._entry

        def enter(estimate: MotionEstimate) -> PlannedPath:
            if entry is None:
                raise PlanningError("gate_required", "Approach the gate before authorizing entry.")
            self._check_axial_start(estimate, entry)
            return entry

        return await self._run(enter)

    async def park(self, target: Vec2) -> MotionResult:
        def leave(estimate: MotionEstimate) -> PlannedPath:
            g = self._geometry
            plan = plan_park(g.pickup, target, g, self._zone, other_payload=self._other)
            self._check_axial_start(estimate, plan)
            return plan

        return await self._run(leave)

    def _check_axial_start(self, estimate: MotionEstimate, plan: PlannedPath) -> None:
        """The pose can have changed while waiting for authorization or release."""
        fix = estimate.fix
        yaw_error = abs(wrap_angle(estimate.yaw_rad - self._geometry.entry_yaw_rad)) + estimate.yaw_error_rad
        if (
            fix.position.distance_to(plan.path.start) > plan.arrival_tolerance_m
            or fix.uncertainty.worst_std() > self._config.arrival_max_sigma_m
            or yaw_error > self._config.arrival_yaw_tolerance_rad
        ):
            raise PlanningError("not_aligned", "Check position, heading and uncertainty before the axial leg.")

    async def stop(self) -> None:
        self._interrupted = True
        self._entry = None
        await self._stop_drive()

    async def _stop_drive(self) -> None:
        async def brake() -> None:
            async with asyncio.timeout(self._config.control_period_s + self._config.fix_timeout_s):
                async with self._writing:
                    await self._wheels.stop()

        # An owner cancelled during cleanup must not release the drive while
        # the previous velocity is still latched in the actuators.
        self._stops += 1
        pending = asyncio.create_task(brake())
        cancelled = False
        try:
            while not pending.done():
                try:
                    await asyncio.shield(pending)
                except asyncio.CancelledError:
                    cancelled = True
            pending.result()
            if cancelled:
                raise asyncio.CancelledError
        finally:
            self._stops -= 1

    async def _run(self, build: Callable[[MotionEstimate], PlannedPath]) -> MotionResult:
        # No await between admission and claiming the drive. A refused caller must
        # never stop a move already in progress or consume its pending entry.
        if self._active or self._stops:
            return MotionResult.failed("busy", "Another motion is active.")
        self._active = True
        self._entry = None
        self._interrupted = False
        try:
            try:
                result = await self._drive(build)
            except PlanningError as error:
                result = MotionResult.failed(error.code, error.message)
            except Exception:
                logger.exception("Payload motion failed")
                result = MotionResult.failed("control_failed", "Could not read the pose, latch or drive the wheels.")
            finally:
                await self._stop_drive()
            if self._interrupted:
                return MotionResult.failed("stopped", "Motion interrupted.")
            return result
        except Exception:
            logger.exception("Payload wheel stop failed")
            return MotionResult.failed("stop_failed", "Could not confirm the wheel stop.")
        finally:
            self._active = False

    async def _drive(self, build: Callable[[MotionEstimate], PlannedPath]) -> MotionResult:
        cfg = self._config
        start = previous = self._clock()
        follower = None
        while not self._interrupted:
            now = self._clock()
            if now - start >= self._timeout_s:
                return MotionResult.failed("motion_timeout", "The motion deadline expired.")
            if now < previous or now - previous > cfg.fix_timeout_s:
                return MotionResult.failed("control_overrun", "Control clock discontinuity.")
            previous = now
            contact = self._contact()
            if not isinstance(contact, bool):
                return MotionResult.failed("invalid_contact", "Latch state is unavailable.")
            estimate = self._estimates.read(now)
            if follower is None:
                if contact:
                    return MotionResult.failed("unexpected_contact", "The latch was already closed before moving.")
                if estimate is None:
                    if now - start >= cfg.hold_timeout_s:
                        return MotionResult.failed("position_lost", "No usable estimate to start the move.")
                    await self._stop_drive()
                    await self._sleep(cfg.control_period_s)
                    continue
                follower = PathFollower(build(estimate), cfg, self._zone)

            observed_at = self._clock()
            if observed_at - now > cfg.fix_timeout_s:
                return MotionResult.failed("control_overrun", "The sensor or planner exceeded the control deadline.")
            decision = follower.step(
                observed_at,
                estimate.yaw_rad if estimate else 0.0,
                estimate.fix if estimate else None,
                contact=contact,
                yaw_error_rad=estimate.yaw_error_rad if estimate else 0.0,
            )
            if follower.finished:
                position = estimate.fix.position if estimate else None
                return MotionResult(position, decision.failure)
            velocity = decision.velocity
            if estimate is not None and estimate.quality == "degraded":
                speed = math.hypot(velocity.vx_m_s, velocity.vy_m_s)
                if speed > cfg.degraded_speed_m_s:
                    scale = cfg.degraded_speed_m_s / speed
                    velocity = BodyVelocity(velocity.vx_m_s * scale, velocity.vy_m_s * scale, velocity.yaw_rate_rad_s)
            async with asyncio.timeout(cfg.control_period_s):
                async with self._writing:
                    if self._interrupted:
                        break
                    if decision.mode is MotionMode.HOLDING or (
                        estimate is not None and self._clock() > estimate.fix.timestamp_s + cfg.fix_timeout_s
                    ):
                        await self._wheels.stop()
                    else:
                        await self._wheels.set_body_velocity(velocity)
            if not self._interrupted:
                await self._sleep(max(0.0, now + cfg.control_period_s - self._clock()))
        return MotionResult.failed("stopped", "Motion interrupted.")
