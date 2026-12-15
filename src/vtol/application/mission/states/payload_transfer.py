import asyncio
from collections.abc import Callable
from functools import partial

from loguru import logger

from shared.contracts.geometry import Position
from shared.contracts.messages import CommandReceipt, ParkingAborted, ParkingCompleted
from vtol.application.mission.context import MissionContext
from vtol.application.mission.decisions import MissionProgress, MissionProgressStatus
from vtol.application.mission.services import MissionServices
from vtol.application.mission.states.base import ExecutableMissionState
from vtol.domain.drone import DroneMode, HoldPosition, LandedState
from vtol.domain.mission.flight_section import FlightSection


class PayloadTransferState(ExecutableMissionState):
    section = FlightSection.PAYLOAD_TRANSFER
    status = MissionProgressStatus.WAITING
    description = "Payload drop is not implemented; waiting for the FC to resume the mission."

    def __init__(
        self, services: MissionServices, *, touchdown_s: float, planned_delivery: bool, mission_id: int | None
    ):
        super().__init__(services)
        self._touchdown_s = touchdown_s
        self._planned_delivery = planned_delivery
        self._mission_id = mission_id
        self._transfer_started_s: float | None = None
        self._payload_request: asyncio.Task[CommandReceipt] | None = None
        self._accepted_command_id: str | None = None
        self._ready_to_return = False
        self._command: str | None = None
        self._command_at_s = 0.0
        self._qloiter_confirmed = False

    @property
    def name(self) -> str:
        return "payload_transfer"

    async def exec(self, input: MissionContext) -> MissionProgress:
        from vtol.application.mission.states.vtol_takeoff import VtolTakeoffState

        if self._planned_delivery:
            return await self._execute_delivery(input)
        status = input.drone_status
        if (
            status is not None
            and status.connected
            and status.armed
            and input.fresh_landed_state(self.services.configuration.landed_status_timeout_s)
            in (LandedState.TAKEOFF, LandedState.IN_AIR)
        ):
            return self.transition(
                VtolTakeoffState(self.services), "FC started the VTOL takeoff after the payload stop."
            )
        return await super().exec(input)

    async def _execute_delivery(self, input: MissionContext) -> MissionProgress:
        from vtol.application.mission.states.failed import MissionFailedState
        from vtol.application.mission.states.vtol_takeoff import VtolTakeoffState

        status = input.drone_status
        config = self.services.configuration
        dlz = config.dlz_delivery
        landing_seq = config.precision_landing_item_seq
        takeoff_seq = landing_seq + 1
        current_seq = input.current_mission_item
        now = input.captured_monotonic_s
        self._update_transfer_result(input)
        try:
            if status is None or not status.connected:
                return MissionProgress(self.section, self.status, "Waiting for the flight-controller link at the DLZ.")
            observed_mission_id = input.mission_execution_status.mission_id
            if self._mission_id is not None and observed_mission_id is None:
                return MissionProgress(self.section, self.status, "Waiting for the mission identity at the DLZ.")
            if self._mission_id != observed_mission_id:
                raise RuntimeError("DLZ departure interrupted by a mission change.")
            if self._command == "AUTO" and status.mode is DroneMode.AUTO:
                if current_seq in (takeoff_seq, takeoff_seq + 1) and status.armed:
                    return self.transition(VtolTakeoffState(self.services), "AUTO confirmed for the VTOL departure.")
                if now - self._command_at_s >= config.mode_change_timeout_s:
                    raise RuntimeError("AUTO resumed without confirmation of the return leg.")
                return MissionProgress(self.section, self.status, "Waiting for confirmation of the return leg in AUTO.")
            if self._qloiter_confirmed and status.mode is not DroneMode.QLOITER:
                raise RuntimeError("DLZ departure interrupted after switching to QLOITER.")
            if status.mode not in (DroneMode.QLAND, DroneMode.AUTO) and (
                status.mode is not DroneMode.QLOITER or self._command is None
            ):
                raise RuntimeError("DLZ delivery interrupted by a flight mode change.")
            # ArduPlane resets the mission cursor to 0 on disarm in QLAND.
            # The managed delivery already captured the landing item in AUTO.
            # MISSION_CURRENT can reset before the disarmed HEARTBEAT arrives.
            valid_items = (landing_seq, takeoff_seq)
            if not status.armed or (status.mode is DroneMode.QLAND and self._command is None):
                valid_items += (0,)
            if current_seq is not None and current_seq not in valid_items:
                raise RuntimeError("Unexpected mission item during the DLZ stop.")
            position = HoldPosition(dlz.latitude_deg, dlz.longitude_deg, 0.0)
            ground = (
                input.confirmed_on_ground(config.landed_status_timeout_s, since_s=self._touchdown_s)
                and status.position_timestamp_s is not None
                and 0 <= now - status.position_timestamp_s < config.landed_status_timeout_s
                and status.groundspeed_mps < 0.5
                and current_seq is not None
            )
            if not ground:
                if self._command is not None and now - self._command_at_s >= config.mode_change_timeout_s:
                    raise TimeoutError("Ground telemetry was not confirmed during DLZ departure.")
                return MissionProgress(self.section, self.status, "Waiting for fresh, stationary ground telemetry.")
            distance = position.horizontal_error_m(status)
            if distance > 5:
                raise RuntimeError("QuadPlane is outside the DLZ departure area.")
            if not self._ready_to_return and self._transfer_started_s is None and not status.armed and distance <= 1.2:
                self._start_transfer(now)
            if self._ready_to_return:
                await self._resume(input, takeoff_seq)
        except Exception as error:
            if self._command in ("arm", "AUTO") and status is not None and status.armed:
                try:
                    await asyncio.to_thread(self.services.drone.request_ground_arm, False, expected_seq=takeoff_seq)
                except Exception:
                    logger.exception("DLZ: unable to request disarm after the departure was interrupted.")
            return self.transition(MissionFailedState(str(error)), str(error), MissionProgressStatus.FAILED)
        description = (
            "Resuming the mission after the DLZ stop."
            if self._ready_to_return
            else "Waiting for the payload confirmation."
        )
        return MissionProgress(self.section, self.status, description)

    def _start_transfer(self, now: float) -> None:
        self._transfer_started_s = now
        payload_id = self.services.configuration.dlz_delivery.payload_id
        peer = self.services.payload_peer
        if payload_id is None:
            logger.info("DLZ: local simulated payload release requested.")
        elif peer is None:
            logger.warning(
                "DLZ: no configured connection to payload {}. Waiting for the departure deadline.", payload_id
            )
        else:
            logger.info("DLZ: requesting deposit from payload {}.", payload_id)
            self._payload_request = asyncio.create_task(
                peer.request_undock(Position(0, 0, 0)), name="dlz-payload-request"
            )

    def _update_transfer_result(self, input: MissionContext) -> None:
        if self._ready_to_return:
            return
        dlz = self.services.configuration.dlz_delivery
        deadline = self._touchdown_s + dlz.ground_timeout_s
        now = input.captured_monotonic_s
        request = self._payload_request
        if request is not None and request.done():
            self._payload_request = None
            try:
                receipt = request.result()
                if receipt.accepted:
                    self._accepted_command_id = receipt.command_id
                else:
                    logger.warning("DLZ: payload rejected the deposit request: {}", receipt.rejection_reason)
            except Exception as error:
                logger.warning("DLZ: deposit request did not reach the payload or its reply was lost: {}", error)
        confirmed = False
        if self._transfer_started_s is not None:
            if dlz.payload_id is None and dlz.simulated_confirmation_s is not None:
                simulated_at = self._transfer_started_s + dlz.simulated_confirmation_s
                confirmed = simulated_at < deadline and now >= simulated_at
            elif self._accepted_command_id is not None:
                result = next(
                    (
                        observation.event
                        for observation in input.payload_observations
                        if observation.payload_id == dlz.payload_id
                        and isinstance(observation.event, (ParkingCompleted, ParkingAborted))
                        and observation.event.command_id == self._accepted_command_id
                        and self._transfer_started_s <= observation.received_monotonic_s < deadline
                        and observation.received_monotonic_s <= now
                    ),
                    None,
                )
                confirmed = isinstance(result, ParkingCompleted)
                if isinstance(result, ParkingAborted):
                    self._accepted_command_id = None
                    logger.warning(
                        "DLZ: payload aborted the deposit ({}). Waiting for the departure deadline.", result.reason
                    )
        if confirmed:
            logger.info("DLZ: payload deposit confirmed. Returning to base.")
        elif now >= deadline:
            logger.warning("DLZ: confirmation deadline reached. Aborting the deposit and returning.")
        else:
            return
        self._ready_to_return = True
        if self._payload_request is not None:
            self._payload_request.cancel()

    async def stop(self, input: MissionContext) -> None:
        if self._payload_request is not None:
            self._payload_request.cancel()
            await asyncio.gather(self._payload_request, return_exceptions=True)
        await super().stop(input)

    async def _resume(self, input: MissionContext, takeoff_seq: int) -> None:
        status = input.drone_status
        drone = self.services.drone
        current_seq = input.current_mission_item
        if status.mode is DroneMode.QLOITER:
            self._qloiter_confirmed = True
        if status.mode is not DroneMode.QLOITER:
            if status.armed:
                return  # Wait for normal auto-disarm after touchdown.
            command = "QLOITER"
            request = partial(
                drone.request_mode,
                DroneMode.QLOITER,
                expected_modes=(status.mode,),
                expected_mission_seq=current_seq,
                expected_armed=False,
            )
        elif current_seq != takeoff_seq:
            command = "select VTOL takeoff"
            request = partial(drone.request_ground_mission_item, takeoff_seq, expected_seq=current_seq)
        elif not status.armed:
            command = "arm"
            request = partial(drone.request_ground_arm, True, expected_seq=takeoff_seq)
        else:
            if self._command not in ("arm", "AUTO"):
                raise RuntimeError("Arming was not initiated by the DLZ departure sequence.")
            command = "AUTO"
            request = partial(
                drone.request_mode,
                DroneMode.AUTO,
                expected_modes=(DroneMode.QLOITER,),
                expected_mission_seq=takeoff_seq,
                expected_armed=True,
            )
        await self._send_once(input.captured_monotonic_s, command, request)

    async def _send_once(self, now: float, command: str, request: Callable[[], bool]) -> None:
        if self._command == command:
            if now - self._command_at_s >= self.services.configuration.mode_change_timeout_s:
                raise TimeoutError(f"Flight controller did not confirm {command}.")
            return
        if await asyncio.to_thread(request):
            self._command = command
            self._command_at_s = now
