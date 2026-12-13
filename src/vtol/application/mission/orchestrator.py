from __future__ import annotations

import asyncio
from collections.abc import Callable
from typing import Protocol

from loguru import logger

from vtol.application.mission.context import MissionContext
from vtol.application.mission.decisions import MissionProgress


class MissionCycle(Protocol):
    """A profile selected at composition time and driven serially by the orchestrator."""

    @property
    def current_state_name(self) -> str: ...

    async def step(self, snapshot: MissionContext) -> MissionProgress: ...

    async def close(self) -> None: ...


class MissionOrchestrator:
    """Drive the VTOL mission state machine from current observation snapshots."""

    def __init__(self, context_provider: Callable[[], MissionContext], cycle: MissionCycle):
        self._context_provider = context_provider
        self._cycle = cycle
        self._closed = False
        self._stepping = False
        self._last_progress: MissionProgress | None = None

    @property
    def current_state_name(self) -> str:
        return self._cycle.current_state_name

    async def step(self, context: MissionContext | None = None) -> MissionProgress:
        if self._closed:
            raise RuntimeError("Mission cycle is closed")
        if self._stepping:
            raise RuntimeError("Mission step already in progress")
        self._stepping = True
        try:
            snapshot = self._context_provider() if context is None else context
            progress = await self._cycle.step(snapshot)
        finally:
            self._stepping = False
        if progress != self._last_progress:
            logger.info(
                "Mission progress: {} (section={}, description={})",
                progress.status.name,
                progress.section.name if progress.section is not None else None,
                progress.description,
            )
            self._last_progress = progress
        else:
            logger.debug("Mission state {} executed", self.current_state_name)
        return progress

    async def run(self, stop_event: asyncio.Event, *, tick_interval: float = 0.1) -> None:
        """Refresh observations and execute one state-machine step per tick."""
        if tick_interval <= 0:
            raise ValueError("tick_interval must be greater than zero")

        try:
            while not stop_event.is_set():
                await self.step()
                try:
                    await asyncio.wait_for(stop_event.wait(), timeout=tick_interval)
                except asyncio.TimeoutError:
                    pass
        finally:
            await self.close()

    async def close(self) -> None:
        if self._closed:
            return
        if self._stepping:
            raise RuntimeError("Cannot close the mission during a step")
        self._closed = True
        await self._cycle.close()
