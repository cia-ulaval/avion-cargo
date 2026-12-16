"""Shared Gazebo reference for the FArUco marker, synthetic guidance and scoring."""

from dataclasses import dataclass
from xml.etree import ElementTree as ET


@dataclass(frozen=True, slots=True)
class DlzCenter:
    east: float
    north: float
    up: float

    @classmethod
    def from_world(cls, world: ET.Element) -> "DlzCenter":
        pose = world.findtext("include[name='faruco_dlz']/pose")
        if not pose:
            raise ValueError("Missing faruco_dlz pose in the Gazebo world")
        east, north, up = map(float, pose.split()[:3])
        return cls(east, north, up)

    def relative_ned(self, pose: dict) -> tuple[float, float, float]:
        """Vector from the aircraft to the marker, converting Gazebo ENU to NED."""
        return self.north - pose["y"], self.east - pose["x"], pose["z"] - self.up
