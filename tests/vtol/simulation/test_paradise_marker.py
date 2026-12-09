from pathlib import Path
from xml.etree import ElementTree as ET

import cv2
import numpy as np
import pytest

from vtol.domain.markers import FractalType, MarkerType
from vtol.infrastructure.persistence.autolander_configuration_reader import AutolanderConfigurationReader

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
