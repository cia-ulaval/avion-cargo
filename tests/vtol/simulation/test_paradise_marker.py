from pathlib import Path
from xml.etree import ElementTree as ET

import cv2
import numpy as np
import pytest

from vtol.domain.markers import FractalType, MarkerType
from vtol.infrastructure.persistence.autolander_configuration_reader import AutolanderConfigurationReader
from vtol.infrastructure.persistence.calibration_repository import CalibrationRepository

SIMULATION = Path(__file__).resolve().parents[3] / "simulation"


def test_full_mission_marker_size_matches_the_gazebo_sticker():
    config = SIMULATION / "config/main_vtol_config.json"
    target = AutolanderConfigurationReader(config).read().targeted_marker
    assert target.marker_type is MarkerType.FARUCO
    assert target.fractal_type is FractalType.FRACTAL_5L_6
    assert target.id is None

    model_dir = SIMULATION / "models/faruco_dlz"
    model = ET.parse(model_dir / "model.sdf")
    mesh = model.find(".//visual[@name='faruco_sticker']/geometry/mesh")
    sticker = model_dir / mesh.findtext("uri")
    scale_x = float(mesh.findtext("scale").split()[0])
    vertices_x = [float(line.split()[1]) for line in sticker.read_text().splitlines() if line.startswith("v ")]
    sticker_width_m = (max(vertices_x) - min(vertices_x)) * scale_x

    material = sticker.with_suffix(".mtl").read_text().splitlines()
    texture_name = next(line.split(maxsplit=1)[1] for line in material if line.startswith("map_Kd "))
    texture = cv2.imread(str(sticker.with_name(texture_name)), cv2.IMREAD_GRAYSCALE)
    _, black_columns = np.nonzero(texture < 128)
    black_width_px = black_columns.max() - black_columns.min() + 1
    assert target.length == pytest.approx(sticker_width_m * black_width_px / texture.shape[1])


def test_full_mission_calibration_matches_the_downward_camera_model():
    config = AutolanderConfigurationReader(SIMULATION / "config/main_vtol_config.json").read().camera_config
    calibration = CalibrationRepository().set_calibration_filepath(config.calibration_filepath).load_calibration_data()
    model = ET.parse(SIMULATION / "models/vtol/model.sdf")
    sensor = model.find(".//sensor[@name='downward_camera']")
    camera = sensor.find("camera")
    intrinsics = camera.find("lens/intrinsics")
    fx, fy, cx, cy = (float(intrinsics.findtext(key)) for key in ("fx", "fy", "cx", "cy"))
    assert calibration.camera_matrix == pytest.approx(np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1]]))
    assert calibration.camera_width == int(camera.findtext("image/width"))
    assert calibration.camera_height == int(camera.findtext("image/height"))
    assert camera.find("distortion") is None and not calibration.dist_coeffs.any()
    x, y, z = map(float, sensor.findtext("pose").split()[:3])
    assert config.mount.translation_m == pytest.approx((x, -y, -z))


def test_mock_payload_is_parked_clear_of_the_precision_marker():
    world = ET.parse(SIMULATION / "worlds/paradise_vtol_payload_faruco.sdf")
    includes = {entry.findtext("name"): entry for entry in world.findall("world/include")}
    dlz = tuple(map(float, includes["faruco_dlz"].findtext("pose").split()[:2]))
    payload = tuple(map(float, includes["payload"].findtext("pose").split()[:2]))
    assert max(abs(a - b) for a, b in zip(dlz, payload)) > 8 * 0.3048 / 2 + 0.25
