import asyncio
from enum import Enum, auto
from functools import partial

from vtol.application.intervention.contracts import Departure
from vtol.application.mission.context import MissionContext
from vtol.domain.drone import Drone, DroneMode, LandedState
from vtol.domain.mission.plan import DlzRoute


class _Command(Enum):
    HOVER = auto()
    SELECT = auto()
    ARM = auto()
    AUTO = auto()


class DepartureSequence:
    """ArduPlane-specific, guarded handshake. Commands advance only upon FC observation."""

    def __init__(self, drone: Drone, route: DlzRoute, timeout_s: float, landed_timeout_s: float):
        self._drone = drone
        self._route = route
        self._timeout_s = timeout_s
        self._landed_timeout_s = landed_timeout_s
        self._last: _Command | None = None
        self._sent_at = 0.0

    def status(self, snapshot: MissionContext) -> Departure:
        status = snapshot.drone_status
        if self._last is None:
            return Departure.WAITING
        expired = snapshot.captured_monotonic_s - self._sent_at >= self._timeout_s
        if status is not None and status.connected:
            seq = snapshot.current_mission_item
            if self._last is _Command.AUTO and status.mode is DroneMode.AUTO:
                correct_leg = seq is not None and seq in (self._route.departure, self._route.following)
                if (
                    correct_leg
                    and status.armed
                    and snapshot.fresh_landed_state(self._landed_timeout_s, since_s=self._sent_at)
                    in (LandedState.TAKEOFF, LandedState.IN_AIR)
                ):
                    return Departure.CONFIRMED
                if not status.armed or (seq is not None and not correct_leg):
                    return Departure.INTERRUPTED
            elif self._last is not _Command.HOVER and status.mode is not DroneMode.QLOITER:
                return Departure.INTERRUPTED
        return Departure.INTERRUPTED if expired else Departure.RUNNING

    async def advance(self, snapshot: MissionContext) -> bool:
        status = snapshot.drone_status
        seq = snapshot.current_mission_item
        takeoff = self._route.departure
        if seq is None or status is None or not status.connected:
            return False
        if status.mode is not DroneMode.QLOITER:
            if status.armed or self._last is not None:
                return False
            command = _Command.HOVER
            send = partial(
                self._drone.request_mode,
                DroneMode.QLOITER,
                expected_modes=(status.mode,),
                expected_revision=self._route.revision,
                expected_mission_seq=seq,
                expected_armed=False,
            )
        elif self._last is None:
            raise RuntimeError("External ground mode change")
        elif seq != takeoff:
            if status.armed or self._last in (_Command.ARM, _Command.AUTO):
                raise RuntimeError("Unexpected cursor during DLZ departure")
            command = _Command.SELECT
            send = partial(
                self._drone.request_ground_mission_item,
                takeoff,
                expected_revision=self._route.revision,
                expected_seq=seq,
            )
        elif not status.armed:
            if self._last is _Command.AUTO:
                raise RuntimeError("Unexpected disarm during DLZ departure")
            command = _Command.ARM
            send = partial(
                self._drone.request_ground_arm, True, expected_revision=self._route.revision, expected_seq=takeoff
            )
        else:
            if self._last not in (_Command.ARM, _Command.AUTO):
                raise RuntimeError("Arming was not initiated by this departure")
            command = _Command.AUTO
            send = partial(
                self._drone.request_mode,
                DroneMode.AUTO,
                expected_modes=(DroneMode.QLOITER,),
                expected_revision=self._route.revision,
                expected_mission_seq=takeoff,
                expected_armed=True,
            )
        if self._last is command:
            return True
        if not await asyncio.to_thread(send):
            return False
        self._last = command
        self._sent_at = snapshot.captured_monotonic_s
        return True

    async def abort(self, snapshot: MissionContext):
        status = snapshot.drone_status
        if self._last in (_Command.ARM, _Command.AUTO) and status and status.armed:
            await asyncio.to_thread(
                self._drone.request_ground_arm,
                False,
                expected_revision=self._route.revision,
                expected_seq=self._route.departure,
            )
