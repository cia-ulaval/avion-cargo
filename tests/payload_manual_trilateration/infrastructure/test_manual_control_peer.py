import asyncio
import json
import math
from concurrent.futures import Future
from types import SimpleNamespace

import pytest

from payload_manual_trilateration.domain.manual_control import ManualControlCommand, ReferenceVelocity
from payload_manual_trilateration.infrastructure.d3kble.manual_control_peer import (
    D3kbleManualControlPeer,
    ManualControlProtocolError,
    decode_manual_control_message,
    encode_manual_control_message,
)
from shared.contracts.geometry import Position, PositionEstimate
from shared.infrastructure.d3kble.router import D3kbleMessageRouter
from tests.d3kble_fakes import FakeIncomingRequest
from payload.domain.imu.calibration import ImuCalibrationRequest, ImuCalibrationResult
from payload_manual_trilateration.infrastructure.d3kble.imu_calibration_protocol import (
    encode_calibration_accepted,
    encode_calibration_request,
)


class FakeTicket:
    def __init__(self):
        self.ack_future = Future()


class FakeComms:
    def __init__(self):
        self.sent = None
        self.sent_messages = []
        self.ticket = None
        self.tickets = []

    def bind_asyncio_loop(self, loop):
        self.loop = loop

    def send(self, peer_id, payload):
        self.sent = (peer_id, payload)
        self.sent_messages.append((peer_id, payload))
        self.ticket = FakeTicket()
        self.tickets.append(self.ticket)
        return self.ticket

    def on_message(self, callback=None):
        self.message_handler = callback

    def on_request(self, callback=None):
        self.request_handler = callback


class FakeNode:
    def __init__(self):
        self.comms = FakeComms()


def test_manual_control_protocol_round_trips_drive_and_state_commands():
    command = ManualControlCommand("test-session", 7, "drive", ReferenceVelocity(0.12, -0.04, 0.5))
    assert decode_manual_control_message(encode_manual_control_message(command)) == command

    for name in ("arm", "stop", "disarm", "status"):
        command = ManualControlCommand("test-session", 8, name)
        assert decode_manual_control_message(encode_manual_control_message(command)) == command


@pytest.mark.parametrize(
    "payload",
    [
        {"protocol": "wrong", "version": 1, "type": "arm", "session_id": "s", "sequence": 0},
        {"protocol": "payload-manual-control", "version": True, "type": "arm", "session_id": "s", "sequence": 0},
        {"protocol": "payload-manual-control", "version": 3, "type": "arm", "session_id": "s", "sequence": 0},
        {"protocol": "payload-manual-control", "version": 1, "type": "arm", "session_id": "s", "sequence": True},
        {"protocol": "payload-manual-control", "version": 1, "type": "arm", "sequence": 0},
        {
            "protocol": "payload-manual-control",
            "version": 1,
            "type": "drive",
            "session_id": "s",
            "sequence": 0,
            "vx_m_s": float("nan"),
            "vy_m_s": 0.0,
            "yaw_rate_rad_s": 0.0,
        },
        {
            "protocol": "payload-manual-control",
            "version": 1,
            "type": "drive",
            "session_id": "s",
            "sequence": 0,
            "vx_m_s": True,
            "vy_m_s": 0.0,
            "yaw_rate_rad_s": 0.0,
        },
        {
            "protocol": "payload-manual-control",
            "version": 1,
            "type": "arm",
            "session_id": "s",
            "sequence": 0,
            "vx_m_s": 0.0,
        },
    ],
)
def test_manual_control_protocol_rejects_invalid_messages(payload):
    with pytest.raises(ManualControlProtocolError):
        decode_manual_control_message(payload)


@pytest.mark.asyncio
async def test_peer_routes_only_registered_peer_and_coalesces_drive_setpoints():
    node = FakeNode()
    router = D3kbleMessageRouter(node)
    peer = D3kbleManualControlPeer(node, router, controller_peer_id=50, queue_size=4)
    await peer.start()

    handler = node.comms.message_handler
    # The router dispatches by sender peer ID.
    handler(
        SimpleNamespace(
            peer_id=51,
            payload=encode_manual_control_message(ManualControlCommand("test-session", 1, "arm")),
        )
    )
    handler(
        SimpleNamespace(
            peer_id=50,
            payload=encode_manual_control_message(
                ManualControlCommand("test-session", 2, "drive", ReferenceVelocity(0.1, 0, 0))
            ),
        )
    )
    handler(
        SimpleNamespace(
            peer_id=50,
            payload=encode_manual_control_message(
                ManualControlCommand("test-session", 3, "drive", ReferenceVelocity(0.2, 0, 0))
            ),
        )
    )

    events = peer.events()
    received = await anext(events)
    assert received.command_type == "drive"
    assert received.sequence == 3
    assert received.velocity.vx_m_s == pytest.approx(0.2)

    await events.aclose()
    peer.close()
    router.close()


@pytest.mark.asyncio
async def test_peer_sends_payload_arm_state_acknowledgement():
    node = FakeNode()
    router = D3kbleMessageRouter(node)
    peer = D3kbleManualControlPeer(node, router, controller_peer_id=50)

    await peer.send_status("ui-session", 12, True, True)

    peer_id, payload = node.comms.sent
    assert peer_id == 50
    assert payload == {
        "protocol": "payload-manual-control-status",
        "version": 1,
        "type": "status",
        "session_id": "ui-session",
        "sequence": 12,
        "armed": True,
        "session_active": True,
    }
    # The acknowledgement future intentionally remains unresolved. State
    # reporting must not hold up the manual command consumer while it waits.
    assert not node.comms.ticket.ack_future.done()
    router.close()


@pytest.mark.asyncio
async def test_positioning_telemetry_fits_d3kble_496_byte_envelope():
    node = FakeNode()
    router = D3kbleMessageRouter(node)
    peer = D3kbleManualControlPeer(node, router, controller_peer_id=2)
    estimate = PositionEstimate(
        position=Position(0.0318, 0.1995, 0.081),
        residual_m=0.0052,
        anchor_ids=("anchor-3", "anchor-4", "anchor-5"),
        sequence=12345,
        device_monotonic_us=242_672_000,
        covariance_xy_m2=(0.000185, 0.000002, 0.000125),
        quality="good",
    )
    state_estimate = SimpleNamespace(
        sequence=12345,
        published_at_monotonic_ns=123456789,
        frame_id="vtol_gravity_aligned_frame",
        reference_point="payload_chassis_origin",
        x_m=0.0198,
        y_m=0.2055,
        vx_m_s=0.1,
        vy_m_s=-0.02,
        yaw_rad=0.3,
        yaw_rate_rad_s=0.01,
        covariance=tuple(tuple(0.0001 if row == column else 0.0 for column in range(6)) for row in range(6)),
        quality="good",
    )
    snapshot = SimpleNamespace(
        tag_estimate=estimate,
        state_estimate=state_estimate,
        heading=SimpleNamespace(initialized=True, angle_rad=0.3, variance_rad2=0.01),
        status="tracking",
        anchors_xy_m=(
            ("anchor-3", -1.0, -0.6),
            ("anchor-4", 1.0, -0.6),
            ("anchor-5", 0.0, 1.2),
        ),
        payload_to_tag_xy_m=(0.012, -0.006),
        tag_height_m=0.081,
        motion_updates=8,
        rejected_motion_updates=1,
        heading_initialization_streak=3,
        motion_innovation_norm_m_s=0.012,
        yaw_rate_variance_rad2_s2=0.04,
    )

    await peer.send_positioning(snapshot)
    frame_ticket = node.comms.ticket
    assert node.comms.sent[1]["protocol"] == "payload-manual-position-frame"
    assert node.comms.sent[1]["frame_id"] == "vtol_gravity_aligned_frame"
    frame_envelope = {
        "v": 1,
        "id": "0" * 32,
        "kind": "message",
        "payload": node.comms.sent[1],
    }
    frame_encoded = json.dumps(frame_envelope, separators=(",", ":"), ensure_ascii=False).encode("utf-8")
    assert len(frame_encoded) <= 496
    frame_ticket.ack_future.set_result({"accepted": True})
    # The frame ACK releases the single-flight gate; the latest position can
    # then be queued immediately.
    await peer.send_positioning(snapshot)
    peer_id, payload = node.comms.sent
    assert peer_id == 2
    assert payload["protocol"] == "payload-manual-position"
    assert payload["version"] == 2
    assert payload["e"][0] == 0.0198
    assert payload["e"][1] == 0.2055
    assert payload["p"] == [0.0318, 0.1995]
    assert len(payload["e"]) == 10
    assert payload["e"][6:9] == [0.0001, 0.0, 0.0001]
    assert payload["m"][1] == pytest.approx(0.0001)
    assert payload["m"][2] == pytest.approx(0.0001)
    assert payload["m"][3] == 8
    assert payload["m"][4] == 1

    envelope = {
        "v": 1,
        "id": "0" * 32,
        "kind": "message",
        "payload": payload,
    }
    encoded = json.dumps(envelope, separators=(",", ":"), ensure_ascii=False).encode("utf-8")
    assert len(encoded) <= 496
    router.close()


@pytest.mark.asyncio
async def test_peer_reports_waiting_for_fresh_ranges_without_a_position_estimate():
    node = FakeNode()
    router = D3kbleMessageRouter(node)
    peer = D3kbleManualControlPeer(node, router, controller_peer_id=2)
    snapshot = SimpleNamespace(
        tag_estimate=None,
        status="waiting_for_fresh_ranges",
        range_count=2,
        rejected_range_count=4,
        anchors_xy_m=(
            ("anchor-3", -1.0, -0.6),
            ("anchor-4", 1.0, -0.6),
            ("anchor-5", 0.0, 1.2),
        ),
        payload_to_tag_xy_m=(0.012, -0.006),
        tag_height_m=0.081,
    )

    await peer.send_positioning(snapshot)
    frame_ticket = node.comms.ticket
    assert node.comms.sent[1]["protocol"] == "payload-manual-position-frame"
    frame_ticket.ack_future.set_result({"accepted": True})

    await peer.send_positioning(snapshot)

    peer_id, payload = node.comms.sent
    assert peer_id == 2
    assert payload == {
        "protocol": "payload-manual-position-status",
        "version": 1,
        "type": "status",
        "status": "waiting_for_fresh_ranges",
        "range_count": 2,
        "rejected_ranges": 4,
    }
    router.close()


@pytest.mark.asyncio
async def test_peer_does_not_retransmit_the_same_position_sequence():
    node = FakeNode()
    router = D3kbleMessageRouter(node)
    peer = D3kbleManualControlPeer(node, router, controller_peer_id=2)
    estimate = PositionEstimate(
        position=Position(0.0318, 0.1995, 0.081),
        residual_m=0.0052,
        anchor_ids=("anchor-3", "anchor-4", "anchor-5"),
        sequence=12345,
        device_monotonic_us=242_672_000,
        covariance_xy_m2=(0.000185, 0.000002, 0.000125),
        quality="good",
    )
    snapshot = SimpleNamespace(
        tag_estimate=estimate,
        heading=SimpleNamespace(initialized=True, angle_rad=0.3, variance_rad2=0.01),
        status="tracking",
        anchors_xy_m=(
            ("anchor-3", -1.0, -0.6),
            ("anchor-4", 1.0, -0.6),
            ("anchor-5", 0.0, 1.2),
        ),
        payload_to_tag_xy_m=(0.012, -0.006),
        tag_height_m=0.081,
        range_count=3,
        rejected_range_count=0,
        state_estimate=None,
        motion_updates=0,
        rejected_motion_updates=0,
        heading_initialization_streak=0,
        motion_innovation_norm_m_s=None,
        yaw_rate_variance_rad2_s2=math.pi**2,
    )

    await peer.send_positioning(snapshot)
    frame_ticket = node.comms.ticket
    frame_ticket.ack_future.set_result({"accepted": True})
    await peer.send_positioning(snapshot)
    last_sent = node.comms.sent

    await peer.send_positioning(snapshot)
    assert node.comms.sent == last_sent
    router.close()


@pytest.mark.asyncio
async def test_positioning_sender_coalesces_backlog_and_sends_only_latest_estimate():
    node = FakeNode()
    router = D3kbleMessageRouter(node)
    peer = D3kbleManualControlPeer(node, router, controller_peer_id=2)

    def make_snapshot(sequence: int, x: float):
        estimate = PositionEstimate(
            position=Position(x + 0.012, 0.0, 0.081),
            residual_m=0.005,
            anchor_ids=("anchor-3", "anchor-4", "anchor-5"),
            sequence=sequence,
            device_monotonic_us=sequence * 20_000,
            covariance_xy_m2=(0.0001, 0.0, 0.0001),
            quality="good",
        )
        return SimpleNamespace(
            tag_estimate=estimate,
            heading=SimpleNamespace(initialized=True, angle_rad=0.0, variance_rad2=0.01),
            status="tracking",
            anchors_xy_m=(
                ("anchor-3", -1.0, -0.6),
                ("anchor-4", 1.0, -0.6),
                ("anchor-5", 0.0, 1.2),
            ),
            payload_to_tag_xy_m=(0.012, 0.0),
            tag_height_m=0.081,
            range_count=3,
            rejected_range_count=0,
            motion_updates=3,
            rejected_motion_updates=0,
            heading_initialization_streak=3,
            motion_innovation_norm_m_s=0.01,
            yaw_rate_variance_rad2_s2=0.25,
            state_estimate=None,
        )

    # The frame is sent once, and no position is queued until it is ACKed.
    await peer.send_positioning(make_snapshot(1, 0.0))
    assert len(node.comms.sent_messages) == 1
    frame_ticket = node.comms.ticket
    frame_ticket.ack_future.set_result({"accepted": True})

    # First position starts the reliable BLE transaction.
    await peer.send_positioning(make_snapshot(2, 0.1))
    assert len(node.comms.sent_messages) == 2
    position_ticket = node.comms.ticket
    assert node.comms.sent[1]["sequence"] == 2

    # While the ACK is pending, all intermediate updates replace one pending
    # snapshot in memory. They must not add messages to the D3K FIFO queue.
    await peer.send_positioning(make_snapshot(3, 0.2))
    await peer.send_positioning(make_snapshot(4, 0.3))
    await peer.send_positioning(make_snapshot(5, 0.4))
    assert len(node.comms.sent_messages) == 2
    assert peer.coalesced_positioning_updates == 3

    # Once sequence 2 is accepted, the next send carries the newest state
    # (sequence 5); sequences 3 and 4 are intentionally discarded.
    position_ticket.ack_future.set_result({"accepted": True})
    await asyncio.sleep(0.11)
    await peer.send_positioning(make_snapshot(5, 0.4))
    assert len(node.comms.sent_messages) == 3
    assert node.comms.sent[1]["sequence"] == 5

    router.close()


@pytest.mark.asyncio
async def test_peer_exposes_calibration_as_a_dedicated_ble_request_and_queues_it_once():
    node = FakeNode()
    router = D3kbleMessageRouter(node)
    peer = D3kbleManualControlPeer(node, router, controller_peer_id=50, queue_size=4)
    await peer.start()

    request = ImuCalibrationRequest("calibration-123", True)
    encoded = encode_calibration_request(request)
    response = await node.comms.request_handler(FakeIncomingRequest(50, encoded))
    assert response == encode_calibration_accepted(request.request_id)

    requests = peer.calibration_requests()
    assert await anext(requests) == request

    # A retransmitted request receives the same acceptance, but is not executed twice.
    duplicate_response = await node.comms.request_handler(FakeIncomingRequest(50, encoded))
    assert duplicate_response == response
    with pytest.raises(asyncio.TimeoutError):
        await asyncio.wait_for(anext(requests), timeout=0.01)

    await requests.aclose()
    peer.close()
    router.close()


@pytest.mark.asyncio
async def test_peer_reports_calibration_status_as_a_payload_message():
    node = FakeNode()
    router = D3kbleMessageRouter(node)
    peer = D3kbleManualControlPeer(node, router, controller_peer_id=50)

    result = ImuCalibrationResult(10.0, 2, True)
    await peer.send_imu_calibration_status(
        "calibration-456", "completed", message="saved", result=result
    )
    peer_id, payload = node.comms.sent
    assert peer_id == 50
    assert payload["protocol"] == "payload-imu-calibration"
    assert payload["type"] == "status"
    assert payload["request_id"] == "calibration-456"
    assert payload["state"] == "completed"
    assert payload["result"] == {
        "elapsed_seconds": 10.0,
        "magnetometer_accuracy": 2,
        "calibration_data_saved": True,
    }


def test_calibration_request_protocol_requires_explicit_stationary_attestation():
    from payload_manual_trilateration.infrastructure.d3kble.imu_calibration_protocol import (
        decode_calibration_request,
    )

    request = ImuCalibrationRequest("calibration-123", True)
    encoded = encode_calibration_request(request)
    assert encoded["operator_confirmed_stationary"] is True
    assert decode_calibration_request(encoded) == request

    invalid = dict(encoded)
    invalid["operator_confirmed_stationary"] = "yes"
    with pytest.raises(ValueError, match="must be a boolean"):
        decode_calibration_request(invalid)
