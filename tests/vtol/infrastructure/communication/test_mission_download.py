from types import SimpleNamespace
from unittest.mock import Mock

from pymavlink.dialects.v20 import ardupilotmega as mav

from vtol.domain.mission.plan import LegKind
from vtol.infrastructure.communication.mavlink.mission_download import MissionDownload


def item(seq, command=mav.MAV_CMD_NAV_LOITER_UNLIM, x=279780703):
    return mav.MAVLink_mission_item_int_message(255, 191, seq, 3, command, 0, 1, 0, 0, 0, 0, x, -820250184, 7)


def test_only_a_complete_ordered_plan_for_our_component_is_published():
    wire = SimpleNamespace(source_system=255, source_component=191, mav=Mock())
    client = MissionDownload()
    client.observe_cursor(9, 2)
    client.poll(wire, (1, 1), 0)
    wire.mav.mission_request_list_send.assert_called_once_with(1, 1, 0)

    def receive(message):
        client.receive(wire, (1, 1), message, 0.3)

    receive(mav.MAVLink_mission_count_message(255, 190, 3))
    receive(mav.MAVLink_mission_count_message(255, 191, 3, 1))
    wire.mav.mission_request_int_send.assert_not_called()
    receive(mav.MAVLink_mission_count_message(255, 191, 2))
    receive(item(1))
    wire.mav.mission_request_int_send.assert_called_once_with(1, 1, 0, 0)
    receive(item(0))
    receive(item(0))
    assert client.plan is None
    receive(item(1, mav.MAV_CMD_NAV_VTOL_TAKEOFF))
    wire.mav.mission_ack_send.assert_called_once_with(1, 1, mav.MAV_MISSION_ACCEPTED, 0)
    first = client.plan
    assert [leg.kind for leg in first.items] == [LegKind.HOLD, LegKind.VTOL_TAKEOFF]
    assert first.items[0].latitude_deg == 27.9780703
    client.observe_cursor(10, 2)
    assert client.plan is None
    client.poll(wire, (1, 1), 0.4)
    receive(mav.MAVLink_mission_count_message(255, 191, 2))
    receive(item(0, x=1))
    receive(item(1, mav.MAV_CMD_NAV_VTOL_TAKEOFF))
    assert client.plan.revision != first.revision
    client.poll(wire, (1, 1), 36)
    assert client.plan is None


def test_incomplete_download_times_out_and_restarts_without_blocking_the_link():
    wire = SimpleNamespace(source_system=255, source_component=191, mav=Mock())
    client = MissionDownload()
    for t in (0, 0.1, 1, 2, 3, 4, 6):
        client.poll(wire, (1, 1), t)
    assert wire.mav.mission_request_list_send.call_count == 4
    assert client.plan is None


def test_home_can_move_on_disarm_but_a_changed_flight_leg_invalidates_the_revision():
    client = MissionDownload()
    wire = SimpleNamespace(source_system=255, source_component=191, mav=Mock())

    def download(now, home, hold):
        client.poll(wire, (1, 1), now)
        for message in (
            mav.MAVLink_mission_count_message(255, 191, 2),
            item(0, mav.MAV_CMD_NAV_WAYPOINT, x=home),
            item(1, x=hold),
        ):
            client.receive(wire, (1, 1), message, now)
        return client.plan.revision

    assert download(0, 100, 200) == download(16, 200, 200)
    assert download(32, 200, 201) != download(48, 200, 200)
