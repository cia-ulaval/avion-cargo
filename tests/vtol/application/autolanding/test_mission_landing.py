import asyncio
from threading import Event
from unittest.mock import Mock

import pytest

from vtol.application.autolanding.mission_landing import MissionPrecisionLanding


def test_stopping_during_camera_startup_waits_for_cleanup_and_allows_another_session():
    async def scenario():
        opening = Event()
        release = Event()
        service = Mock(owns_drone=False)

        def open_camera():
            opening.set()
            assert release.wait(timeout=2)

        service.track_target.side_effect = open_camera
        factory = Mock(return_value=service)
        session = MissionPrecisionLanding(factory)
        await session.start()
        assert await asyncio.to_thread(opening.wait, 2)
        # Startup is incomplete: publishing must not race camera initialization.
        await session.step(Mock())
        service.publish_target_position.assert_not_called()
        stopping = asyncio.create_task(session.stop())
        await asyncio.sleep(0)
        assert not stopping.done()
        release.set()
        await asyncio.wait_for(stopping, timeout=2)
        service.stop.assert_called_once()
        await session.start()
        await session.stop()
        assert factory.call_count == 2
        assert service.stop.call_count == 2

    asyncio.run(scenario())


def test_startup_failure_is_visible_and_partial_resources_are_closed():
    async def scenario():
        service = Mock(owns_drone=False)
        service.stream_video.side_effect = RuntimeError("stream startup failed")
        session = MissionPrecisionLanding(lambda: service)
        await session.start()
        with pytest.raises(RuntimeError, match="stream startup failed"):
            for _ in range(100):
                await session.step(Mock())
                await asyncio.sleep(0.001)
        await session.stop()
        await session.stop()
        service.stop.assert_called_once()

    asyncio.run(scenario())


def test_cancelling_publication_waits_for_transport_operation_before_closing():
    async def scenario():
        publishing = Event()
        release = Event()
        service = Mock(owns_drone=False)

        def publish(_status, *, allowed):
            publishing.set()
            assert release.wait(timeout=2)

        service.publish_target_position.side_effect = publish
        session = MissionPrecisionLanding(lambda: service)
        await session.start()

        async def publish_when_ready():
            while not publishing.is_set():
                await session.step(Mock())
                await asyncio.sleep(0.001)

        task = asyncio.create_task(publish_when_ready())
        assert await asyncio.to_thread(publishing.wait, 2)
        task.cancel()
        with pytest.raises(asyncio.CancelledError):
            await task
        stopping = asyncio.create_task(session.stop())
        await asyncio.sleep(0)
        service.stop.assert_not_called()
        release.set()
        await asyncio.wait_for(stopping, timeout=2)
        service.stop.assert_called_once()

    asyncio.run(scenario())
