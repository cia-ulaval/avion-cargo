import asyncio

from payload.application.runtime import PayloadApplicationRuntime
from payload.infrastructure.simulated_transfers import SimulatedTransfers
from shared.contracts.geometry import Position
from shared.contracts.messages import (
    DockRequest,
    ParkingCompleted,
    PayloadStatusRequested,
    UndockRequest,
)
from shared.contracts.payload_state import DockingLatchState, PayloadState, PayloadStatus


class FakePlanePeer:
    def __init__(self):
        self.receipts = []
        self.status_reports = []

    async def acknowledge_command(self, receipt):
        self.receipts.append(receipt)

    async def respond_status_request(self, request_id, report):
        self.status_reports.append((request_id, report))


class FakeDistanceSensor:
    pass


def test_unimplemented_dock_and_undock_are_explicitly_rejected() -> None:
    async def scenario():
        plane = FakePlanePeer()
        runtime = PayloadApplicationRuntime(plane, FakeDistanceSensor())

        await runtime._reject_unsupported_command(DockRequest("dock-1"))
        await runtime._reject_unsupported_command(UndockRequest("park-1", Position(1.0, 2.0, 0.0)))

        assert [receipt.command_id for receipt in plane.receipts] == ["dock-1", "park-1"]
        assert all(not receipt.accepted for receipt in plane.receipts)
        assert all(receipt.rejection_reason.code == "not_implemented" for receipt in plane.receipts)

    asyncio.run(scenario())


def test_status_query_reports_unknown_instead_of_managing_payload_state() -> None:
    async def scenario():
        plane = FakePlanePeer()
        runtime = PayloadApplicationRuntime(plane, FakeDistanceSensor())
        await runtime._report_unknown_status(PayloadStatusRequested("status-1"))

        request_id, report = plane.status_reports[0]
        assert request_id == "status-1"
        assert report.state == PayloadState(PayloadStatus.UNKNOWN, DockingLatchState.UNKNOWN)
        assert report.position is None
        assert report.sequence == 0

    asyncio.run(scenario())


def test_simulated_undock_acknowledges_then_reports_completion(tmp_path) -> None:
    async def scenario():
        target = Position(0, 0, 0)
        stop = asyncio.Event()
        acknowledged = asyncio.Event()
        completed = asyncio.Event()
        events = []

        class SimulatedPlanePeer(FakePlanePeer):
            async def events(self):
                yield UndockRequest("deposit", target)
                await stop.wait()

            async def acknowledge_command(self, receipt):
                await super().acknowledge_command(receipt)
                acknowledged.set()

            async def report_operation_event(self, event):
                events.append(event)
                completed.set()

        class QuietDistanceSensor:
            async def events(self):
                yield await asyncio.Future()

        plane = SimulatedPlanePeer()
        transfers = SimulatedTransfers(tmp_path / "commands.db", "payload", undock_s=0.05, dock_s=None)
        runtime = PayloadApplicationRuntime(plane, QuietDistanceSensor(), transfers=transfers)
        task = asyncio.create_task(runtime.run(stop))
        try:
            await asyncio.wait_for(acknowledged.wait(), timeout=1)
            assert plane.receipts[0].accepted
            assert not events
            await asyncio.wait_for(completed.wait(), timeout=1)
            assert events == [ParkingCompleted("deposit", target)]
        finally:
            stop.set()
            await task

    asyncio.run(scenario())
