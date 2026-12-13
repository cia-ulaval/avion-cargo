import asyncio
import time
from unittest.mock import AsyncMock

from vtol.application.mission.services import PrecisionLanding
from vtol.application.mission.vision import VisionSession
from vtol.domain.models import Pose3D
from vtol.domain.tracking import TargetMeasurement


def test_one_camera_session_can_publish_between_decisions_and_stop_while_armed(sample_drone_status):
    async def scenario():
        landing = AsyncMock(spec=PrecisionLanding)
        status = sample_drone_status()
        status.armed = True
        sent = asyncio.Event()
        result = TargetMeasurement(Pose3D(0, 0, 4), time.monotonic())

        async def publish(status, *, allowed):
            assert allowed()
            if landing.step.await_count == 2:
                sent.set()
            return result

        landing.step.side_effect = publish
        vision = VisionSession(landing, 0.002)
        await vision.set_required(True)
        await vision.set_required(True)
        await asyncio.sleep(0.01)
        landing.start.assert_awaited_once()
        landing.step.assert_not_called()
        await vision.read(status, time.monotonic())
        await asyncio.wait_for(sent.wait(), timeout=1)
        assert await vision.read(status, time.monotonic()) == result
        permission = landing.step.await_args.kwargs["allowed"]
        assert await vision.read(None, time.monotonic()) is None
        assert not permission()
        count = landing.step.await_count
        await vision.set_required(False)
        await vision.close()
        assert landing.step.await_count == count
        landing.stop.assert_awaited_once()

    asyncio.run(scenario())
