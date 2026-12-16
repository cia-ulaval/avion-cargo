"""Read-only MAVLink mission client. Only the connection owner polls the wire."""

import hashlib
import math
from dataclasses import dataclass, field

from pymavlink.dialects.v20 import ardupilotmega as mav

from vtol.domain.mission.plan import FlightPlan, LegKind, PlanItem

_KINDS = {
    mav.MAV_CMD_NAV_LOITER_UNLIM: LegKind.HOLD,
    mav.MAV_CMD_NAV_VTOL_TAKEOFF: LegKind.VTOL_TAKEOFF,
    mav.MAV_CMD_NAV_TAKEOFF: LegKind.TAKEOFF,
}
_GLOBAL_FRAMES = {
    mav.MAV_FRAME_GLOBAL,
    mav.MAV_FRAME_GLOBAL_RELATIVE_ALT,
    mav.MAV_FRAME_GLOBAL_TERRAIN_ALT,
    mav.MAV_FRAME_GLOBAL_INT,
    mav.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
    mav.MAV_FRAME_GLOBAL_TERRAIN_ALT_INT,
}


@dataclass
class _Download:
    count: int | None = None
    items: list[PlanItem] = field(default_factory=list)
    fingerprint: list[tuple] = field(default_factory=list)
    attempts: int = 0
    retry_at: float = 0.0


class MissionDownload:
    """One request in flight. Publish only whole plans, invalidate on link/plan changes."""

    def __init__(self):
        self.plan: FlightPlan | None = None
        self._download: _Download | None = None
        self._refresh_at = 0.0
        self._expires_at = 0.0
        self._mission_id: int | None = None
        self._total: int | None = None

    def invalidate(self):
        self.plan = None
        self._download = None
        self._refresh_at = 0.0

    def observe_cursor(self, mission_id: int | None, total: int | None):
        if (mission_id and mission_id != self._mission_id) or (total and total != self._total):
            self.invalidate()
        self._mission_id = mission_id
        self._total = total

    def poll(self, connection, target: tuple[int, int], now: float):
        if now >= self._expires_at:
            self.plan = None
        if self._download is None:
            if now < self._refresh_at:
                return
            self._download = _Download()
        tx = self._download
        if now < tx.retry_at:
            return
        if tx.attempts >= 3:
            self._download = None
            self._refresh_at = now + 2
            return
        if tx.count is None:
            connection.mav.mission_request_list_send(*target, mav.MAV_MISSION_TYPE_MISSION)
        else:
            connection.mav.mission_request_int_send(*target, len(tx.items), mav.MAV_MISSION_TYPE_MISSION)
        tx.attempts += 1
        tx.retry_at = now + 1

    def receive(self, connection, target: tuple[int, int], message, now: float):
        tx = self._download
        if tx is None or getattr(message, "mission_type", 0) != mav.MAV_MISSION_TYPE_MISSION:
            return
        if (message.target_system, message.target_component) != (connection.source_system, connection.source_component):
            return
        if message.get_type() == "MISSION_COUNT":
            if tx.count is not None:
                return
            count = int(message.count)
            opaque_id = getattr(message, "opaque_id", 0)
            if count > 4096 or (opaque_id and self._mission_id and opaque_id != self._mission_id):
                self.invalidate()
                self._refresh_at = now + 2
                return
            tx.count = count
            if not count or (self.plan and len(self.plan.items) != count):
                self.plan = None
        elif message.get_type() == "MISSION_ITEM_INT":
            if tx.count is None or message.seq != len(tx.items):
                return
            kind = _KINDS.get(message.command, LegKind.OTHER)
            lat, lon = message.x / 1e7, message.y / 1e7
            if kind is LegKind.HOLD and (
                message.frame not in _GLOBAL_FRAMES
                or not math.isfinite(message.z)
                or not -90 <= lat <= 90
                or not -180 <= lon <= 180
            ):
                self.invalidate()
                self._refresh_at = now + 2
                return
            tx.items.append(PlanItem(message.seq, kind, lat, lon))
            # ArduPlane synthesizes waypoint zero from AHRS home. It moves on disarm
            # and is never an executable mission leg (AP_Mission::read_cmd_from_storage).
            home = message.seq == 0 and message.command == mav.MAV_CMD_NAV_WAYPOINT
            # 'current' moves with the aircraft and must not change the plan revision.
            tx.fingerprint.append(
                (
                    message.command,
                    message.frame,
                    None if home else message.x,
                    None if home else message.y,
                    None if home else message.z,
                    message.param1,
                    message.param2,
                    message.param3,
                    message.param4,
                    message.autocontinue,
                )
            )
        else:
            return

        if len(tx.items) == tx.count:
            connection.mav.mission_ack_send(*target, mav.MAV_MISSION_ACCEPTED, mav.MAV_MISSION_TYPE_MISSION)
            revision = hashlib.sha256(repr(tx.fingerprint).encode()).hexdigest()
            self.plan = FlightPlan(revision, tuple(tx.items)) if tx.items else None
            self._download = None
            # Older dialects lack mission_id. Recheck even when the item count is unchanged.
            self._refresh_at = now + (15 if self.plan else 2)
            self._expires_at = now + 35
        else:
            tx.attempts = 0
            tx.retry_at = 0
            self.poll(connection, target, now)
