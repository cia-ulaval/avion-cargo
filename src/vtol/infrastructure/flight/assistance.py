"""Translate an ArduPlane sortie into observations for landing assistance."""

import asyncio

from vtol.application.intervention.assistance import AssistanceObservation
from vtol.application.intervention.contracts import DispatchStatus
from vtol.application.mission.configuration import MissionConfiguration
from vtol.application.mission.context import MissionContext
from vtol.domain.drone import Drone, DroneMode, LandedState, VtolState
from vtol.infrastructure.flight.ardupilot import flight_condition


class ArduPlaneAssistance:
    def __init__(self, drone: Drone, config: MissionConfiguration):
        self._drone = drone
        self._landing_item = config.precision_landing_item_seq
        self._landed_timeout_s = config.landed_status_timeout_s

    def observe(self, snapshot: MissionContext) -> AssistanceObservation:
        now = snapshot.captured_monotonic_s
        status = snapshot.drone_status
        if status is None or not status.connected:
            return AssistanceObservation(now)

        landed = snapshot.fresh_landed_state(self._landed_timeout_s)
        on_ground = landed is LandedState.ON_GROUND
        auto = status.mode is DroneMode.AUTO
        takeoff = status.mode is DroneMode.TAKEOFF
        return AssistanceObservation(
            now,
            condition=flight_condition(status.mode),
            initial_takeoff=status.armed and (takeoff or (auto and on_ground)),
            takeoff_complete=(
                not takeoff
                and landed is LandedState.IN_AIR
                and status.vtol_state in (VtolState.FIXED_WING, VtolState.UNDEFINED)
            ),
            planned_landing=(
                auto
                and self._landing_item is not None
                and snapshot.current_mission_item == self._landing_item
                and status.vtol_state is VtolState.MULTICOPTER
                and landed is not LandedState.UNKNOWN
            ),
            # Even a stale ground report inhibits publication. Only a fresh one confirms touchdown.
            can_assist=status.armed and status.landed_state is not LandedState.ON_GROUND,
            airborne=status.armed and landed in (LandedState.IN_AIR, LandedState.LANDING),
            hover_since_s=status.mode_since_monotonic_s if status.mode is DroneMode.QLOITER else None,
            continuity_limit_s=status.heartbeat_timeout_s,
            touchdown_s=status.landed_state_timestamp_s if on_ground else None,
            departure_started=status.armed and landed in (LandedState.TAKEOFF, LandedState.IN_AIR),
            returning=status.armed and status.vtol_state is VtolState.FIXED_WING and landed is LandedState.IN_AIR,
            sortie_complete=on_ground and not status.armed,
        )

    async def request_landing(self) -> DispatchStatus:
        sent = await asyncio.to_thread(self._drone.request_mode, DroneMode.QLAND, expected_modes=(DroneMode.QLOITER,))
        return DispatchStatus.SENT if sent else DispatchStatus.NOT_SENT
