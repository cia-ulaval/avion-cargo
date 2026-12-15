import asyncio
import math

from loguru import logger

from vtol.application.mission.context import MissionContext
from vtol.application.mission.decisions import MissionProgress, MissionProgressStatus
from vtol.application.mission.services import MissionServices
from vtol.application.mission.states.base import ExecutableMissionState
from vtol.domain.drone import DroneMode, HoldPosition, LandedState
from vtol.domain.mission.flight_section import FlightSection
from vtol.domain.models import Pose3D


class VtolLandState(ExecutableMissionState):
    section = FlightSection.VTOL_LAND
    description = "Publishing precision landing targets during the FC's VTOL landing."

    def __init__(self, services: MissionServices):
        super().__init__(services)
        self._entered_at_s: float | None = None
        self._started = False
        self._planned_delivery = False
        self._mission_id: int | None = None
        self._qloiter_requested = False
        self._qland_requested = False
        self._descent_started = False
        self._precloiter_enabled = False
        self._mode_requested_at_s = 0.0
        self._last_target_at_s: float | None = None
        self._centered_since_s: float | None = None

    @property
    def name(self) -> str:
        return "vtol_land"

    async def start(self, input: MissionContext) -> None:
        await super().start(input)
        self._entered_at_s = input.captured_monotonic_s
        status = input.drone_status
        self._planned_delivery = (
            self.services.configuration.dlz_delivery is not None
            and status is not None
            and status.mode is DroneMode.AUTO
            and input.precision_landing_active(self.services.configuration)
        )
        self._mission_id = input.mission_execution_status.mission_id

    async def exec(self, input: MissionContext) -> MissionProgress:
        from vtol.application.mission.states.failed import MissionFailedState
        from vtol.application.mission.states.idle import IdleState
        from vtol.application.mission.states.payload_transfer import PayloadTransferState

        status = input.drone_status
        config = self.services.configuration
        if self._planned_delivery and (
            status is None
            or not status.connected
            or status.mode not in (DroneMode.AUTO, DroneMode.QLOITER, DroneMode.QLAND)
            or self._mission_id != input.mission_execution_status.mission_id
        ):
            return self.transition(IdleState(self.services), "DLZ delivery interrupted by the flight controller.")
        if (
            self._planned_delivery
            and status.mode is DroneMode.QLAND
            and not (self._qland_requested or self._descent_started)
        ):
            self._planned_delivery = False
        managed_loiter = self._planned_delivery and self._qloiter_requested and status.mode is DroneMode.QLOITER
        if input.confirmed_on_ground(config.landed_status_timeout_s, since_s=self._entered_at_s):
            if config.dlz_delivery is not None and not self._planned_delivery:
                return self.transition(IdleState(self.services, observe_takeoff=True), "Precision landing complete.")
            return self.transition(
                PayloadTransferState(
                    self.services,
                    touchdown_s=input.captured_monotonic_s,
                    planned_delivery=self._planned_delivery,
                    mission_id=self._mission_id,
                ),
                "Touchdown confirmed by the flight controller.",
            )
        if not managed_loiter and not input.precision_landing_active(config):
            return self.transition(
                IdleState(self.services), "Precision landing interrupted by flight-controller status."
            )
        if not status.armed or status.landed_state is LandedState.ON_GROUND:
            return MissionProgress(self.section, self.status, "Waiting for a fresh touchdown confirmation.")
        try:
            if not self._started:
                self._started = True
                await self.services.landing.start()
            target = await self.services.landing.step(status)
            if self._planned_delivery:
                await self._advance_precision_approach(input, target)
        except Exception as error:
            return self.transition(MissionFailedState(str(error)), str(error), MissionProgressStatus.FAILED)
        if managed_loiter and not self._qland_requested:
            return MissionProgress(
                self.section, self.status, "Holding in QLOITER until the precision target is centered."
            )
        return await super().exec(input)

    async def _advance_precision_approach(self, input: MissionContext, target: Pose3D | None) -> None:
        status = input.drone_status
        config = self.services.configuration
        drone = self.services.drone
        seq = config.precision_landing_item_seq
        now = input.captured_monotonic_s
        if input.current_mission_item != seq:
            return
        if self._last_target_at_s is None or now - self._last_target_at_s >= 0.4:
            self._centered_since_s = None
        if target is not None:
            self._last_target_at_s = now
        if status.mode is DroneMode.QLAND:
            if self._qloiter_requested and not self._qland_requested:
                if now - self._mode_requested_at_s >= config.mode_change_timeout_s:
                    raise TimeoutError("Flight controller did not confirm precision QLOITER")
                await asyncio.to_thread(drone.hold_qloiter_altitude, expected_seq=seq)
                return
            await asyncio.to_thread(drone.release_qloiter_altitude)
            self._descent_started = True
            if self._precloiter_enabled:
                await asyncio.to_thread(drone.request_precision_loiter, False, expected_seq=seq)
                self._precloiter_enabled = False
            if status.relative_altitude > 3 and (
                status.precision_target_acquired_at_s is None
                or (self._last_target_at_s is not None and now - self._last_target_at_s >= 1.5)
            ):
                await self._request_qloiter(input)
            return

        if status.mode is DroneMode.AUTO:
            delivery = config.dlz_delivery
            dlz = HoldPosition(delivery.latitude_deg, delivery.longitude_deg, 0.0)
            if self._qloiter_requested:
                if now - self._mode_requested_at_s >= config.mode_change_timeout_s:
                    raise TimeoutError("Flight controller did not confirm precision QLOITER")
                await asyncio.to_thread(drone.hold_qloiter_altitude, expected_seq=seq)
            elif (
                status.position_timestamp_s is not None
                and 0 <= now - status.position_timestamp_s < config.landed_status_timeout_s
                and status.groundspeed_mps < 0.8
                and abs(status.speed) < 0.45
                and 4 <= status.relative_altitude <= 9
                and dlz.horizontal_error_m(status) < delivery.precision_loiter_radius_m
            ):
                await self._request_qloiter(input)
            return

        if not await asyncio.to_thread(drone.hold_qloiter_altitude, expected_seq=seq):
            raise RuntimeError("Neutral throttle could not be maintained in precision QLOITER")
        if self._qland_requested:
            if now - self._mode_requested_at_s >= config.mode_change_timeout_s:
                raise TimeoutError("Flight controller did not confirm QLAND")
            return
        if target is None:
            return
        acquired_at = status.precision_target_acquired_at_s
        if (
            acquired_at is None
            or acquired_at < self._entered_at_s
            or status.groundspeed_mps >= 0.5
            or abs(status.speed) >= 0.35
            or not self._target_centered(target, input)
        ):
            self._centered_since_s = None
            return
        if self._centered_since_s is None:
            self._centered_since_s = now
        elif now - self._centered_since_s >= 2:
            self._qland_requested = await asyncio.to_thread(
                drone.request_mode,
                DroneMode.QLAND,
                expected_modes=(DroneMode.QLOITER,),
                expected_mission_seq=seq,
                expected_armed=True,
            )
            if self._qland_requested:
                self._mode_requested_at_s = now
                logger.info("DLZ: precision target centered for 2 s. Requesting QLAND.")

    async def _request_qloiter(self, input: MissionContext) -> None:
        drone = self.services.drone
        seq = self.services.configuration.precision_landing_item_seq
        if not await asyncio.to_thread(drone.hold_qloiter_altitude, expected_seq=seq):
            return
        if not await asyncio.to_thread(drone.request_precision_loiter, True, expected_seq=seq):
            return
        self._precloiter_enabled = True
        self._qloiter_requested = await asyncio.to_thread(
            drone.request_mode,
            DroneMode.QLOITER,
            expected_modes=(input.drone_status.mode,),
            expected_mission_seq=seq,
            expected_armed=True,
        )
        if self._qloiter_requested:
            self._qland_requested = False
            self._centered_since_s = None
            self._mode_requested_at_s = input.captured_monotonic_s
            logger.info("DLZ: requesting QLOITER. Holding altitude while the precision target settles.")

    @staticmethod
    def _target_centered(target: Pose3D, input: MissionContext) -> bool:
        status = input.drone_status
        if (
            status.roll_rad is None
            or status.pitch_rad is None
            or status.attitude_timestamp_s is None
            or not 0 <= input.captured_monotonic_s - status.attitude_timestamp_s < 0.5
        ):
            return False
        roll, pitch = status.roll_rad, status.pitch_rad
        north = math.cos(pitch) * target.x + math.sin(pitch) * (math.sin(roll) * target.y + math.cos(roll) * target.z)
        east = math.cos(roll) * target.y - math.sin(roll) * target.z
        return math.hypot(north, east) <= 0.65

    async def stop(self, input: MissionContext) -> None:
        try:
            if self.services.configuration.dlz_delivery is not None:
                await asyncio.to_thread(self.services.drone.release_qloiter_altitude)
            if self._precloiter_enabled:
                await asyncio.to_thread(
                    self.services.drone.request_precision_loiter,
                    False,
                    expected_seq=self.services.configuration.precision_landing_item_seq,
                )
        finally:
            if self._started:
                await self.services.landing.stop()
        await super().stop(input)
