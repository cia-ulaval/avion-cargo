from __future__ import annotations

import json
from dataclasses import dataclass, field
from pathlib import Path

from vtol.application.mission.configuration import DlzDeliveryConfiguration, MissionConfiguration
from vtol.infrastructure.d3kble.configuration import VtolRuntimeConfiguration
from vtol.infrastructure.persistence.autolander_configuration_reader import AutolanderConfigurationReader
from vtol.infrastructure.persistence.configuration_models import AutolanderConfiguration


@dataclass(frozen=True, slots=True)
class VtolApplicationConfiguration:
    """
    Unified configuration for all software running on the VTOL's Pi.
    """

    autolanding: AutolanderConfiguration
    d3kble: VtolRuntimeConfiguration
    mission: MissionConfiguration = field(default_factory=MissionConfiguration)

    @classmethod
    def from_file(cls, path: str | Path) -> VtolApplicationConfiguration:
        config_path = Path(path)
        document = json.loads(config_path.read_text(encoding="utf-8"))
        if not isinstance(document, dict):
            raise ValueError("Root JSON must be an object")
        mission = document.get("mission", {})
        if not isinstance(mission, dict):
            raise ValueError("'mission' configuration must be a JSON object")
        try:
            if mission.get("dlz_delivery") is not None:
                mission = {**mission, "dlz_delivery": DlzDeliveryConfiguration(**mission["dlz_delivery"])}
            mission_configuration = MissionConfiguration(**mission)
        except TypeError as error:
            raise ValueError(f"Invalid mission configuration: {error}") from error
        return cls(
            autolanding=AutolanderConfigurationReader(config_path).read(),
            d3kble=VtolRuntimeConfiguration.from_file(config_path),
            mission=mission_configuration,
        )
