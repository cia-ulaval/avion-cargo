"""Opt-in deterministic payload simulator. No access to actuators or sensors."""

import asyncio
import json
import sqlite3
import time
from collections.abc import Callable
from contextlib import closing
from pathlib import Path

from payload.application.transfers import Transfer
from shared.contracts.messages import (
    CommandReceipt,
    DockingSucceeded,
    DockRequest,
    FailureReason,
    ParkingCompleted,
    UndockRequest,
)


class SimulatedTransfers:
    """A command reserves one simulated completion time, including across process restarts."""

    def __init__(
        self,
        path: Path,
        payload_id: str,
        *,
        undock_s: float | None,
        dock_s: float | None,
        clock: Callable[[], float] = time.time,
    ):
        self._path = path
        self._payload_id = payload_id
        self._undock_s = undock_s
        self._dock_s = dock_s
        self._clock = clock
        self._path.parent.mkdir(parents=True, exist_ok=True)
        with closing(sqlite3.connect(path)) as db:
            db.execute("""CREATE TABLE IF NOT EXISTS simulated_transfers(
                payload TEXT NOT NULL, command TEXT NOT NULL, request TEXT NOT NULL,
                due REAL NOT NULL, PRIMARY KEY(payload,command)
            )""")

    def _reserve(self, command_id: str, request: str, delay: float) -> float | None:
        with closing(sqlite3.connect(self._path, timeout=1)) as db, db:
            db.execute(
                "INSERT OR IGNORE INTO simulated_transfers VALUES(?,?,?,?)",
                (self._payload_id, command_id, request, self._clock() + delay),
            )
            previous, due = db.execute(
                "SELECT request, due FROM simulated_transfers WHERE payload=? AND command=?",
                (self._payload_id, command_id),
            ).fetchone()
            return due if request == previous else None

    async def reserve(self, command: DockRequest | UndockRequest) -> Transfer:
        key = command.command_id
        parking = isinstance(command, UndockRequest)
        delay = self._undock_s if parking else self._dock_s
        if delay is None:
            return Transfer(
                CommandReceipt(key, False, FailureReason("not_implemented", "Simulation disabled for this operation."))
            )
        request = "dock"
        if parking:
            p = command.target_position
            request = json.dumps(["undock", float(p.x), float(p.y), float(p.z)], allow_nan=False)
        due = await asyncio.to_thread(self._reserve, key, request, delay)
        if due is None:
            return Transfer(
                CommandReceipt(
                    key, False, FailureReason("conflict", "Command id already used for a different request.")
                )
            )

        async def result():
            await asyncio.sleep(max(0.0, due - self._clock()))
            if isinstance(command, UndockRequest):
                return ParkingCompleted(key, command.target_position)
            return DockingSucceeded(key)

        return Transfer(CommandReceipt(key, True), result)
