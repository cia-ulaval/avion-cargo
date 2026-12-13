"""Physical invariants of the airframe, independent of Gazebo installation."""

import math
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np

SIMULATION = Path(__file__).resolve().parents[3] / "simulation"


def parameters():
    return {
        fields[0]: float(fields[1])
        for line in (SIMULATION / "config/gazebo_vtol.parm").read_text().splitlines()
        if len(fields := line.split()) >= 2 and not line.lstrip().startswith("#")
    }


def transform(pose):
    x, y, z, roll, pitch, yaw = map(float, pose.split())
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    result = np.eye(4)
    result[:3, :3] = [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]
    result[:3, 3] = x, y, z
    return result


def airframe():
    return ET.parse(SIMULATION / "models/vtol/model.sdf").getroot().find("model")


def test_moving_airframe_uses_analytic_collisions():
    model = airframe()
    assert model.findall("link/collision"), "The aircraft still needs physical collisions"
    assert not model.findall("link/collision/geometry/mesh"), "Dynamic CAD triangle contacts are unstable"
    assert model.findall("link/visual/geometry/mesh"), "Detailed CAD visuals should remain available"


def test_wheels_can_roll_at_flight_speed_without_braking_the_aircraft():
    model = airframe()
    config = parameters()
    weight = sum(float(link.findtext("inertial/mass")) for link in model.findall("link")) * 9.81
    rolling_drag = 0.0
    wheels = [joint for joint in model.findall("joint") if "wheel_joint" in joint.get("name")]
    assert len(wheels) == 4
    for joint in wheels:
        wheel = model.find(f"link[@name='{joint.findtext('child')}']")
        collision = wheel.find("collision")
        radius = float(collision.findtext("geometry/cylinder/radius"))
        speed_limit = float(joint.findtext("axis/limit/velocity"))
        damping = float(joint.findtext("axis/dynamics/damping"))
        # tau = damping * omega; omega = v/r; force = tau/r.
        rolling_drag += damping * config["AIRSPEED_CRUISE"] / radius**2
        assert speed_limit * radius >= config["AIRSPEED_MAX"]
        cylinder_axis = transform(collision.findtext("pose"))[:3, 2]
        joint_axis = np.array(list(map(float, joint.findtext("axis/xyz").split())))
        assert abs(np.dot(cylinder_axis, joint_axis)) > 0.999
    assert rolling_drag < 0.1 * weight, f"Passive wheel damping consumes {rolling_drag:.2f} N"


def test_tyres_are_below_the_body_and_steering_frame():
    model = airframe()
    links = {link.get("name"): link for link in model.findall("link")}

    def link_transform(name):
        pose = links[name].find("pose")
        result = transform(pose.text if pose is not None else "0 0 0 0 0 0")
        relative = pose.get("relative_to") if pose is not None else None
        return link_transform(relative) @ result if relative in links else result

    wheel_bottoms, body_bottoms = [], []
    for name, link in links.items():
        for collision in link.findall("collision"):
            frame = link_transform(name) @ transform(collision.findtext("pose", "0 0 0 0 0 0"))
            geometry = collision.find("geometry")
            if (box := geometry.find("box")) is not None:
                half_sizes = np.array(list(map(float, box.findtext("size").split()))) / 2
                vertical_extent = np.abs(frame[2, :3]) @ half_sizes
            elif (cylinder := geometry.find("cylinder")) is not None:
                radius = float(cylinder.findtext("radius"))
                half_length = float(cylinder.findtext("length")) / 2
                axis_z = frame[2, 2]
                vertical_extent = abs(axis_z) * half_length + radius * math.sqrt(max(0, 1 - axis_z**2))
            else:
                raise AssertionError(f"Unsupported collision for ground clearance: {name}")
            bottom = frame[2, 3] - vertical_extent
            (wheel_bottoms if name.endswith("_wheel") else body_bottoms).append(bottom)
    assert len(wheel_bottoms) == 4
    assert max(wheel_bottoms) - min(wheel_bottoms) < 0.005
    assert min(body_bottoms) - min(wheel_bottoms) > 0.01


def test_paradise_collision_matches_the_visible_terrain_above_the_fallback():
    field = ET.parse(SIMULATION / "models/paradise_field/model.sdf").getroot()
    world = ET.parse(SIMULATION / "worlds/paradise_vtol_payload_faruco.sdf").getroot().find("world")
    visual_mesh = field.find(".//visual/geometry/mesh")
    collision_mesh = field.find(".//collision/geometry/mesh")
    assert visual_mesh is not None and collision_mesh is not None
    assert visual_mesh.findtext("scale", "1 1 1") == collision_mesh.findtext("scale", "1 1 1")
    model_path = SIMULATION / "models/paradise_field"
    vertex_sets = []
    for mesh in (visual_mesh, collision_mesh):
        with (model_path / mesh.findtext("uri")).open() as file:
            vertex_sets.append(
                np.array([tuple(map(float, line.split()[1:])) for line in file if line.startswith("v ")])
            )
    visual_vertices, collision_vertices = vertex_sets
    np.testing.assert_array_equal(visual_vertices, collision_vertices)

    runway = field.find(".//collision[@name='runway_collision']")
    center = transform(runway.findtext("pose"))[:3, 3]
    half = np.array(runway.findtext("geometry/box/size").split(), dtype=float) / 2
    on_slab = (np.abs(visual_vertices[:, :2] - center[:2]) <= half[:2]).all(axis=1)
    assert on_slab.any()
    assert (visual_vertices[on_slab, 2] == center[2] + half[2]).all()

    with (model_path / collision_mesh.findtext("uri")).open() as file:
        indices = np.array(
            [[int(term.split("/")[0]) - 1 for term in line.split()[1:]] for line in file if line.startswith("f ")]
        )
    face_centers = collision_vertices[indices, :2].mean(axis=1)
    assert not (np.abs(face_centers - center[:2]) < half[:2]).all(axis=1).any()

    grounds = [model for model in world.findall("model") if model.find(".//collision/geometry/plane") is not None]
    assert len(grounds) == 1
    ground_pose = transform(grounds[0].findtext("pose", "0 0 0 0 0 0"))
    assert ground_pose[2, 3] < collision_vertices[:, 2].min()


def test_wing_lift_matches_the_recorded_trim_point_and_aircraft_weight():
    # Reference: simulation/config/real_plane_sim_aero_params/aerodynamic_stuff.png.
    # These are aircraft operating-point data, not desired controller settings.
    alpha = math.radians(-0.486)
    speed = 12.96
    model = airframe()
    wings = [
        plugin
        for plugin in model.findall("plugin")
        if plugin.get("filename") == "gz-sim-lift-drag-system"
        and plugin.findtext("link_name") == "main_frame"
        and abs(float(plugin.findtext("cp").split()[1])) > 0.1
    ]
    assert len(wings) == 2
    lift = 0.0
    for wing in wings:
        effective_alpha = float(wing.findtext("a0")) + alpha
        cl = float(wing.findtext("cla")) * effective_alpha
        cd = abs(float(wing.findtext("cda")) * effective_alpha)
        assert math.isclose(cl, 0.867, abs_tol=0.02)
        assert math.isclose(cd, 0.073, abs_tol=0.01)
        physical_stall_angle = float(wing.findtext("alpha_stall")) - float(wing.findtext("a0"))
        assert math.radians(10) < physical_stall_angle < math.radians(20)
        lift += 0.5 * float(wing.findtext("air_density")) * speed**2 * float(wing.findtext("area")) * cl
    weight = sum(float(link.findtext("inertial/mass")) for link in model.findall("link")) * 9.81
    assert 0.9 * weight < lift < 1.1 * weight
