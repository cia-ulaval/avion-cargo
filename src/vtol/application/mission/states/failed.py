from vtol.application.mission.decisions import MissionProgressStatus
from vtol.application.mission.states.base import PassiveMissionState


class MissionFailedState(PassiveMissionState):
    """Keep observing without retrying flight commands after an execution failure."""

    status = MissionProgressStatus.FAILED

    def __init__(self, reason: str):
        self.description = reason

    @property
    def name(self) -> str:
        return "mission_failed"
