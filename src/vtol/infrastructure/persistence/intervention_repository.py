"""Local SQLite implementation of the Pi's intervention journal."""

import json
import sqlite3
from contextlib import closing
from dataclasses import asdict
from pathlib import Path

from vtol.domain.mission.intervention import Intervention, Operation, Phase, TransferStatus


class SQLiteInterventionRepository:
    """One durable record per visit. Reject stale writers before issuing any side effect."""

    def __init__(self, path: Path):
        self._path = Path(path)
        self._path.parent.mkdir(parents=True, exist_ok=True)
        with closing(self._connect()) as db:
            db.execute("""CREATE TABLE IF NOT EXISTS interventions (
                id TEXT PRIMARY KEY, version INTEGER NOT NULL, record TEXT NOT NULL
            )""")

    def _connect(self):
        return sqlite3.connect(self._path, timeout=1)

    @staticmethod
    def _latest(db: sqlite3.Connection) -> Intervention | None:
        row = db.execute("SELECT record FROM interventions ORDER BY rowid DESC LIMIT 1").fetchone()
        if row is None:
            return None
        values = json.loads(row[0])
        values["phase"] = Phase[values["phase"]]
        values["operation"] = Operation[values["operation"]]
        values["transfer"] = TransferStatus[values["transfer"]]
        return Intervention(**values)

    def latest(self) -> Intervention | None:
        with closing(self._connect()) as db:
            return self._latest(db)

    def save(self, intervention: Intervention) -> None:
        data = json.dumps(asdict(intervention), default=lambda value: value.name, allow_nan=False)
        with closing(self._connect()) as db, db:
            db.execute("BEGIN IMMEDIATE")
            previous = self._latest(db)
            if intervention.version == 0:
                if previous and previous.phase is not Phase.STANDBY:
                    raise RuntimeError("Another intervention is already recorded")
                db.execute(
                    "INSERT INTO interventions(id, version, record) VALUES (?, ?, ?)",
                    (intervention.intervention_id, intervention.version, data),
                )
            else:
                if (
                    not previous
                    or previous.intervention_id != intervention.intervention_id
                    or previous.version + 1 != intervention.version
                ):
                    raise RuntimeError("Stale intervention update")
                db.execute(
                    "UPDATE interventions SET version=?, record=? WHERE id=?",
                    (intervention.version, data, intervention.intervention_id),
                )
