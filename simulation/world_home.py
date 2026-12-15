"""Read the ArduPilot home for a vehicle spawned at a Gazebo ENU origin."""

import argparse
import math
from pathlib import Path
from xml.etree import ElementTree as ET


def sitl_home(path: Path, vehicle: str) -> str:
    world = ET.parse(path).getroot().find("world")
    if world is None:
        raise ValueError("world element is missing")
    coordinates = world.find("spherical_coordinates")
    if (
        coordinates is None
        or coordinates.findtext("surface_model", "EARTH_WGS84") != "EARTH_WGS84"
        or coordinates.findtext("world_frame_orientation", "ENU") != "ENU"
        or float(coordinates.findtext("heading_deg", "0")) != 0
    ):
        raise ValueError("SITL requires an unrotated WGS84 east-north-up frame")

    latitude, longitude, elevation = (
        float(coordinates.findtext(tag, "nan")) for tag in ("latitude_deg", "longitude_deg", "elevation")
    )
    if not (-90 <= latitude <= 90 and -180 <= longitude <= 180 and math.isfinite(elevation)):
        raise ValueError("invalid or incomplete world latitude, longitude or elevation")

    include = next((entry for entry in world.findall("include") if entry.findtext("name") == vehicle), None)
    pose = include.find("pose") if include is not None else None
    if pose is None or pose.attrib:
        raise ValueError(f"{vehicle} needs an explicit world pose in radians")
    x, y, z, roll, pitch, yaw = map(float, (pose.text or "").split())
    if x or y or roll or pitch or not all(map(math.isfinite, (z, yaw))):
        raise ValueError(f"{vehicle} must spawn level at the horizontal world origin")

    # Gazebo yaw starts at east and grows counterclockwise. ArduPilot uses
    # a clockwise true heading from north and home altitude at ground level.
    heading = (90 - math.degrees(yaw)) % 360
    return f"{latitude:.8f},{longitude:.8f},{elevation:.3f},{heading:.5f}"


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("world", type=Path)
    parser.add_argument("vehicle")
    args = parser.parse_args()
    try:
        print(sitl_home(args.world, args.vehicle))
    except (ET.ParseError, OSError, ValueError) as error:
        parser.error(f"{args.world}: {error}")
