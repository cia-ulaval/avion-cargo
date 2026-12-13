import asyncio

from payload.infrastructure.simulated_transfers import SimulatedTransfers
from shared.contracts.geometry import Position
from shared.contracts.messages import DockingSucceeded, DockRequest, ParkingCompleted, UndockRequest


def test_duplicate_simulation_requests_reuse_original_result_after_restart(tmp_path):
    now = 100.0

    def create():
        return SimulatedTransfers(tmp_path / "commands.sqlite", "cargo", undock_s=10, dock_s=10, clock=lambda: now)

    async def scenario():
        nonlocal now
        target = Position(1, 2, 0)
        first = create()
        undock = UndockRequest("first", target)
        dock = DockRequest("second")
        assert (await first.reserve(undock)).receipt.accepted
        assert (await first.reserve(dock)).receipt.accepted
        now += 11
        restored = create()
        for request, expected in ((undock, ParkingCompleted("first", target)), (dock, DockingSucceeded("second"))):
            duplicate = await restored.reserve(request)
            assert duplicate.receipt.accepted
            assert await asyncio.wait_for(duplicate.result(), 0.5) == expected
        for request in (DockRequest("first"), UndockRequest("first", Position(0, 0, 0))):
            conflict = await restored.reserve(request)
            assert not conflict.receipt.accepted
            assert conflict.result is None

    asyncio.run(scenario())
