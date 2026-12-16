"""Check that the shipped runway approaches can be flown at their configured speed."""

import math
from pathlib import Path
from xml.etree import ElementTree as ET

import pytest

SIMULATION = Path(__file__).resolve().parents[3] / "simulation"


def parameters(path):
    return {
        fields[0]: float(fields[1])
        for line in path.read_text().splitlines()
        if len(fields := line.split()) >= 2 and not line.lstrip().startswith("#")
    }


def leg(start, end):
    latitude = math.radians(float(end[8]))
    north = math.radians(float(end[8]) - float(start[8])) * 6371000
    east = math.radians(float(end[9]) - float(start[9])) * 6371000 * math.cos(latitude)
    return math.hypot(north, east), math.atan2(east, north)


@pytest.mark.parametrize("mission_path", sorted((SIMULATION / "missions").glob("paradise_*.waypoints")))
def test_runway_approach_is_aligned_and_has_an_achievable_glide_slope(mission_path):
    rows = [line.split() for line in mission_path.read_text().splitlines()[1:] if line.strip()]
    navigation = [row for row in rows[1:] if int(row[3]) in (16, 21, 22)]
    world = ET.parse(SIMULATION / "worlds/paradise_vtol_payload_faruco.sdf").getroot().find("world")
    coordinates = world.find("spherical_coordinates")
    assert tuple(map(float, rows[0][8:11])) == tuple(
        float(coordinates.findtext(tag)) for tag in ("latitude_deg", "longitude_deg", "elevation")
    )
    spawn = next(include for include in world.findall("include") if include.findtext("name") == "vtol")
    runway_course = math.pi / 2 - float(spawn.findtext("pose").split()[-1])
    first_leg, takeoff_course = leg(rows[0], navigation[0])
    assert first_leg > 121.92
    assert abs(math.degrees(takeoff_course - runway_course)) < 1
    pre_approach, final_approach, touchdown = navigation[-3:]
    assert int(touchdown[3]) == 21
    assert int(touchdown[2]) == 3
    assert float(touchdown[10]) == 0
    distance, course = leg(final_approach, touchdown)
    assert abs(math.degrees(course - runway_course)) < 1
    entry_distance, entry_course = leg(pre_approach, final_approach)
    config = parameters(SIMULATION / "config/gazebo_vtol.parm")
    config.update(parameters(SIMULATION / "config/gazebo_fixed_wing_landing.parm"))
    assert entry_distance > 2 * config["WP_RADIUS"]
    assert distance > 2 * config["WP_RADIUS"]
    angle_error = math.atan2(math.sin(course - entry_course), math.cos(course - entry_course))
    assert abs(math.degrees(angle_error)) < 5
    slope = float(final_approach[10]) / distance
    assert 0 < slope <= 0.1
    assert config["TECS_LAND_ARSPD"] * slope < config["TECS_SINK_MAX"]
    assert config["AIRSPEED_STALL"] < config["TECS_LAND_ARSPD"] < config["AIRSPEED_CRUISE"]
    for start, end in zip(navigation, navigation[1:]):
        start_radius = float(start[5]) or config["WP_RADIUS"]
        end_radius = float(end[5]) or config["WP_RADIUS"]
        assert leg(start, end)[0] > start_radius + end_radius


@pytest.mark.parametrize("mission_path", sorted((SIMULATION / "missions").glob("paradise_advanced*.waypoints")))
def test_advanced_intermediate_landing_and_takeoff_match_the_dlz(mission_path):
    rows = [line.split() for line in mission_path.read_text().splitlines()[1:]]
    assert [int(row[0]) for row in rows] == list(range(len(rows)))
    landing_index = next(index for index, row in enumerate(rows) if int(row[3]) == 17)
    assert landing_index == 15
    landing, takeoff = rows[landing_index : landing_index + 2]
    assert [int(item[3]) for item in (rows[1], landing, takeoff, rows[-1])] == [22, 17, 84, 21]
    assert landing[2] == takeoff[2] == "3"
    assert landing[8:10] == takeoff[8:10]
    assert 0 < float(landing[10]) < float(takeoff[10])

    world = ET.parse(SIMULATION / "worlds/paradise_vtol_payload_faruco.sdf").getroot().find("world")
    dlz = next(include for include in world.findall("include") if include.findtext("name") == "faruco_dlz")
    east, north = map(float, dlz.findtext("pose").split()[:2])
    distance, bearing = leg(rows[0], landing)
    assert distance * math.sin(bearing) == pytest.approx(east, abs=0.3)
    assert distance * math.cos(bearing) == pytest.approx(north, abs=0.3)


def test_advanced_waypoints_trace_an_arc_from_the_runway_towards_the_dlz():
    rows = [line.split() for line in (SIMULATION / "missions/paradise_advanced.waypoints").read_text().splitlines()[1:]]
    home = rows[0]
    entry = rows[2]
    landing_index = next(index for index, row in enumerate(rows) if int(row[3]) == 17)
    arc = rows[3 : landing_index - 2]
    assert len(arc) == 10
    entry_distance, runway_course = leg(home, entry)
    assert entry_distance - float(entry[5]) > 121.92
    for step, waypoint in enumerate(arc, start=1):
        assert int(waypoint[3]) == 16
        turn = math.radians(24 * step)
        distance, course = leg(entry, waypoint)
        assert distance == pytest.approx(2 * 114 * math.sin(turn / 2), abs=0.6)
        assert math.remainder(course - runway_course, math.tau) == pytest.approx(-turn / 2, abs=0.01)

    exit_point, approach, dlz = rows[landing_index - 2 : landing_index + 1]
    _, exit_course = leg(exit_point, dlz)
    tangent = runway_course - math.radians(240)
    assert abs(math.remainder(leg(arc[-1], exit_point)[1] - tangent, math.tau)) < math.radians(4)
    assert abs(math.remainder(exit_course - tangent, math.tau)) < math.radians(4)
    assert math.remainder(leg(exit_point, approach)[1] - exit_course, math.tau) == pytest.approx(0, abs=0.01)
