"""Translate ArduPlane observations and guard its commands at the edge of the application."""

import asyncio
import math

from vtol.application.intervention.contracts import Action, Departure, DispatchStatus, FlightCondition, Observation
from vtol.application.mission.configuration import MissionConfiguration
from vtol.application.mission.context import MissionContext
from vtol.application.mission.control import FlightReport
from vtol.application.mission.interpretation import RouteInterpreter
from vtol.domain.drone import Drone, DroneMode, HoldPosition, LandedState, VtolState
from vtol.domain.mission.intervention import Intervention, Phase
from vtol.domain.mission.plan import DlzRoute
from vtol.domain.tracking import TargetMeasurement
from vtol.infrastructure.flight.departure import DepartureSequence


def flight_condition(mode: DroneMode) -> FlightCondition:
    return {
        DroneMode.AUTO: FlightCondition.NAVIGATING,
        DroneMode.QLOITER: FlightCondition.HOVERING,
        DroneMode.QLAND: FlightCondition.DESCENDING,
    }.get(mode, FlightCondition.EXTERNAL_CONTROL)


def _error(snapshot: MissionContext, target: TargetMeasurement | None) -> float | None:
    status = snapshot.drone_status
    if (
        target is None
        or status.roll_rad is None
        or status.pitch_rad is None
        or status.attitude_timestamp_s is None
        or not 0 <= snapshot.captured_monotonic_s - status.attitude_timestamp_s < 0.5
    ):
        return None
    roll, pitch = status.roll_rad, status.pitch_rad
    pose = target.pose
    north = math.cos(pitch) * pose.x + math.sin(pitch) * (math.sin(roll) * pose.y + math.cos(roll) * pose.z)
    east = math.cos(roll) * pose.y - math.sin(roll) * pose.z
    return math.hypot(north, east)


class ArduPlaneIntervention:
    """The only owner of vehicle-specific mode and cursor assumptions for DLZ visits."""

    def __init__(self, drone: Drone, config: MissionConfiguration, interpreter: RouteInterpreter):
        self._drone = drone
        self._config = config
        self._dlz = config.dlz_delivery
        self._center = HoldPosition(self._dlz.latitude_deg, self._dlz.longitude_deg, 0)
        self._interpreter = interpreter
        self._route: DlzRoute | None = None
        self._near = False
        self._hover_route: DlzRoute | None = None
        self._reacquiring = False
        self._departure: DepartureSequence | None = None
        self._departure_ready = False

    def can_publish(self, snapshot: MissionContext, record: Intervention | None) -> bool:
        status = snapshot.drone_status
        if (
            not status
            or not status.connected
            or not status.armed
            or snapshot.fresh_landed_state(self._config.landed_status_timeout_s)
            not in (LandedState.IN_AIR, LandedState.LANDING)
        ):
            return False
        if status.mode is DroneMode.QLAND:
            return True
        plan = snapshot.mission_execution_status.plan
        return bool(
            record
            and record.phase is Phase.PRECISION_LANDING
            and self._route
            and plan
            and record.route_revision == self._route.revision == plan.revision
            and snapshot.current_mission_item == self._route.hold
            and (status.mode is DroneMode.AUTO or (status.mode is DroneMode.QLOITER and self._hover_route is not None))
        )

    def _distance(self, snapshot: MissionContext) -> float:
        status = snapshot.drone_status
        if (
            status.gps_fix_type < 3
            or status.position_timestamp_s is None
            or not 0
            <= snapshot.captured_monotonic_s - status.position_timestamp_s
            < self._config.landed_status_timeout_s
        ):
            return math.inf
        return self._center.horizontal_error_m(status)

    def observe(
        self, snapshot: MissionContext, record: Intervention | None, target: TargetMeasurement | None
    ) -> FlightReport:
        status = snapshot.drone_status
        now = snapshot.captured_monotonic_s
        self._departure_ready = False
        departure = self._departure.status(snapshot) if self._departure else Departure.WAITING
        if not status or not status.connected:
            self._near = False
            return FlightReport(Observation(now, departure=departure))

        plan = snapshot.mission_execution_status.plan
        if not plan or not self._route or self._route.revision != plan.revision:
            self._route = self._interpreter.resolve(plan) if plan else None
        route = self._route
        revision = route.revision if route else None
        seq = snapshot.current_mission_item
        landed = snapshot.fresh_landed_state(self._config.landed_status_timeout_s)
        airborne = status.armed and landed in (LandedState.IN_AIR, LandedState.LANDING)
        distance = self._distance(snapshot)
        valid_fix = math.isfinite(distance)
        outside = valid_fix and distance > self._dlz.vision_exit_m
        on_ground = landed is LandedState.ON_GROUND
        new_sortie = outside and (
            (on_ground and not status.armed)
            or (status.armed and status.mode is DroneMode.TAKEOFF)
            or (
                route is not None
                and status.armed
                and status.mode is DroneMode.AUTO
                and seq is not None
                and seq == route.initial_takeoff
            )
        )
        self._near = airborne and distance <= (self._dlz.vision_exit_m if self._near else self._dlz.vision_entry_m)
        mode = status.mode
        condition = flight_condition(mode)
        manual = airborne and mode is DroneMode.QLAND
        at_hold = route is not None and seq == route.hold
        eligible = not record or record.next_sortie_observed
        changed = bool(not eligible and plan and plan.revision != record.route_revision)
        authorized = route is not None and not changed
        interrupted = changed or condition is FlightCondition.EXTERNAL_CONTROL
        if eligible:
            authorized = bool(
                route
                and at_hold
                and mode is DroneMode.AUTO
                and airborne
                and status.vtol_state is VtolState.MULTICOPTER
                and self._near
            )
        elif record.phase is Phase.PRECISION_LANDING:
            interrupted |= mode is DroneMode.QLOITER and self._hover_route is None
            interrupted |= mode is DroneMode.AUTO and outside
            # During auto-disarm the cursor can reset to zero before the disarmed heartbeat.
            interrupted |= seq is not None and not at_hold and not (mode is DroneMode.QLAND and seq == 0)
        elif route and record.phase in (Phase.PAYLOAD_TRANSFER, Phase.MISSION_RESUMPTION):
            returning = departure is not Departure.WAITING and mode is DroneMode.AUTO
            if not returning:
                interrupted |= seq is not None and seq not in (0, route.hold, route.departure)
                interrupted |= mode is DroneMode.QLOITER and departure is Departure.WAITING
                interrupted |= valid_fix and distance > 5 and on_ground
        stationary = bool(
            authorized
            and on_ground
            and valid_fix
            and distance <= 5
            and status.groundspeed_mps < 0.5
            and seq is not None
            and not interrupted
        )
        self._departure_ready = stationary and (not status.armed or departure is Departure.RUNNING)
        observation = Observation(
            now,
            condition=condition,
            prepare_vision=manual or (eligible and self._near and mode is DroneMode.AUTO),
            authorized=authorized,
            at_hold=at_hold,
            in_position=distance < self._dlz.precision_loiter_radius_m
            and status.groundspeed_mps < 0.8
            and abs(status.speed) < 0.45
            and 4 <= status.relative_altitude <= 9,
            airborne=airborne,
            touchdown=on_ground,
            transfer_ready=stationary and not status.armed and distance <= 1.2,
            departure_ready=self._departure_ready,
            departure=departure,
            acquisition_s=status.precision_target_acquired_at_s,
            measurement_s=target.measured_s if target else None,
            horizontal_error_m=_error(snapshot, target),
            ground_speed_mps=status.groundspeed_mps if valid_fix else None,
            vertical_speed_mps=status.speed if valid_fix else None,
            altitude_m=status.relative_altitude if valid_fix else None,
            interrupted=interrupted,
        )
        return FlightReport(observation, revision, new_sortie, manual, status.flight_request_rejected_at_s)

    async def submit(self, action: Action, snapshot: MissionContext) -> DispatchStatus:
        route = self._route
        if not route:
            return DispatchStatus.NOT_SENT
        if action is Action.REQUEST_PRECISION_HOVER:
            sent = await asyncio.to_thread(self._hover, snapshot, route)
        elif action is Action.REQUEST_LANDING:
            sent = await asyncio.to_thread(
                self._drone.request_mode,
                DroneMode.QLAND,
                expected_modes=(DroneMode.QLOITER,),
                expected_mission_seq=route.hold,
                expected_revision=route.revision,
                expected_armed=True,
            )
        elif action is Action.RESUME_MISSION and self._departure_ready:
            if not self._departure:
                self._departure = DepartureSequence(
                    self._drone, route, self._config.mode_change_timeout_s, self._config.landed_status_timeout_s
                )
            sent = await self._departure.advance(snapshot)
        else:
            return DispatchStatus.NOT_SENT
        return DispatchStatus.SENT if sent else DispatchStatus.NOT_SENT

    def _hover(self, snapshot: MissionContext, route: DlzRoute) -> bool:
        if not self._drone.hold_qloiter_altitude(expected_seq=route.hold, expected_revision=route.revision):
            return False
        enabled = False
        try:
            enabled = self._drone.request_precision_loiter(
                True, expected_seq=route.hold, expected_revision=route.revision
            )
            if enabled and self._drone.request_mode(
                DroneMode.QLOITER,
                expected_modes=(snapshot.drone_status.mode,),
                expected_mission_seq=route.hold,
                expected_revision=route.revision,
                expected_armed=True,
            ):
                self._hover_route = route
                self._reacquiring = snapshot.drone_status.mode is DroneMode.QLAND
                return True
            return False
        finally:
            if self._hover_route is None:
                self._drone.release_qloiter_altitude()
                if enabled:
                    self._drone.request_precision_loiter(
                        False, expected_seq=route.hold, expected_revision=route.revision
                    )

    async def supervise(self, snapshot: MissionContext):
        status = snapshot.drone_status
        if self._departure and self._departure_ready and self._departure.status(snapshot) is Departure.RUNNING:
            await self._departure.advance(snapshot)
        if self._hover_route is not None and status and status.connected:
            if status.mode is DroneMode.QLAND and not self._reacquiring:
                await self._release_hover()
            elif snapshot.current_mission_item == self._hover_route.hold and status.mode in (
                DroneMode.QLOITER,
                DroneMode.AUTO,
                DroneMode.QLAND,
            ):
                if status.mode is DroneMode.QLOITER:
                    self._reacquiring = False
                maintained = await asyncio.to_thread(
                    self._drone.hold_qloiter_altitude,
                    expected_seq=self._hover_route.hold,
                    expected_revision=self._hover_route.revision,
                )
                if not maintained and status.mode is DroneMode.QLOITER:
                    raise RuntimeError("Unable to maintain precision hover")

    async def _release_hover(self):
        if self._hover_route is not None:
            route, self._hover_route = self._hover_route, None
            await asyncio.to_thread(self._drone.release_qloiter_altitude)
            await asyncio.to_thread(
                self._drone.request_precision_loiter, False, expected_seq=route.hold, expected_revision=route.revision
            )

    async def release(self):
        await self._release_hover()
        self._departure = None
        self._near = False

    async def abort(self, snapshot: MissionContext):
        try:
            if self._departure:
                await self._departure.abort(snapshot)
        finally:
            await self.release()
