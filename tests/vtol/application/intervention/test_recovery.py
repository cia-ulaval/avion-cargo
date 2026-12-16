import asyncio
from unittest.mock import Mock

import pytest

from shared.contracts.geometry import Position
from shared.contracts.messages import CommandReceipt, DockingSucceeded, ParkingCompleted
from vtol.application.intervention.manager import InterventionManager
from vtol.application.intervention.operations import PayloadEvidence, SimulatedOperation
from vtol.application.mission.context import MissionContext, PayloadObservation
from vtol.application.mission.transfer import TransferService
from vtol.domain.mission.intervention import Operation, Phase, TransferStatus
from vtol.domain.payload_peer import PayloadPeer
from vtol.infrastructure.persistence.intervention_repository import SQLiteInterventionRepository


def test_restart_preserves_decision_deadline_and_prevents_duplicate_command(tmp_path):
    now = 1000

    def manager(operation=Operation.DEPOSIT):
        return InterventionManager(
            SQLiteInterventionRepository(tmp_path / "test.db"), SimulatedOperation(operation), "cargo", lambda: now
        )

    current = manager()
    first = current.begin("plan")
    current.touchdown(100, 45)
    stale = manager()
    command = current.reserve_transfer()
    with pytest.raises(RuntimeError, match="Stale"):
        stale.reserve_transfer()
    now += 10
    reboot = manager(Operation.RECOVERY)
    assert reboot.current.intervention_id == first.intervention_id
    assert reboot.current.command_id == command
    assert reboot.current.operation is Operation.DEPOSIT
    assert reboot.deadline(2, 45) == 37
    with pytest.raises(RuntimeError, match="second"):
        reboot.reserve_transfer()
    reboot.update(phase=Phase.COMPLETED, transfer=TransferStatus.CONFIRMED)
    with pytest.raises(RuntimeError, match="new sortie"):
        reboot.begin("plan")
    reboot.new_sortie()
    second = reboot.begin("plan")
    assert first.intervention_id != second.intervention_id
    assert second.operation is Operation.RECOVERY


@pytest.mark.parametrize("operation", [Operation.DEPOSIT, Operation.RECOVERY])
def test_result_must_match_reserved_id_payload_operation_and_deadline(tmp_path, operation):
    async def scenario():
        manager = InterventionManager(
            SQLiteInterventionRepository(tmp_path / "test.db"), SimulatedOperation(operation), "cargo"
        )
        manager.begin("plan")
        manager.touchdown(10, 45)
        command = manager.reserve_transfer()
        peer = Mock(spec=PayloadPeer, payload_id="cargo")
        request = peer.request_dock if operation is Operation.RECOVERY else peer.request_undock
        request.return_value = CommandReceipt(command, True)
        transfer = TransferService(peer, None)
        transfer.start(manager.current, 11)
        await asyncio.sleep(0)
        assert request.await_args.kwargs["command_id"] == command
        events = [ParkingCompleted(command, Position(0, 0, 0)), DockingSucceeded(command)]
        right, wrong = events if operation is Operation.DEPOSIT else events[::-1]
        snapshot = MissionContext(
            payload_observations=(PayloadObservation("other", right, 12), PayloadObservation("cargo", wrong, 12)),
            captured_monotonic_s=12,
        )
        assert transfer.observe(manager.current, snapshot, 55) is TransferStatus.ACCEPTED
        manager.update(transfer=TransferStatus.ACCEPTED)
        for t, expected in ((55, TransferStatus.TIMED_OUT), (54.9, TransferStatus.CONFIRMED)):
            snap = MissionContext(
                payload_observations=(PayloadObservation("cargo", right, t),), captured_monotonic_s=55
            )
            assert transfer.observe(manager.current, snap, 55) is expected
        await transfer.close()

    asyncio.run(scenario())


@pytest.mark.parametrize(
    "values,expected",
    [
        ((True, True, False), Operation.DEPOSIT),
        ((False, False, True), Operation.RECOVERY),
        ((None, None, None), Operation.UNKNOWN),
        ((True, False, False), Operation.UNKNOWN),
        ((True, True, True), Operation.UNKNOWN),
        ((False, False, None), Operation.UNKNOWN),
    ],
)
def test_incomplete_or_contradictory_evidence_never_switches_the_operation(values, expected):
    assert PayloadEvidence(*values).operation() is expected
