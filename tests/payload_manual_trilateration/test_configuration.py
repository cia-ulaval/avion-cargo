import json
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

from payload_manual_trilateration.infrastructure.configuration import ManualPayloadTrilaterationConfiguration

ROOT = Path(__file__).resolve().parents[2]
CONFIG_PATH = ROOT / "simulation" / "config" / "payload_manual_trilateration_config.json"


def test_configuration_uses_vtol_gravity_aligned_frame_geometry():
    document = json.loads(CONFIG_PATH.read_text(encoding="utf-8"))
    config = ManualPayloadTrilaterationConfiguration.from_file(CONFIG_PATH)

    assert set(document["sensor_offsets"]) == {
        "payload_chassis_origin_z_in_vtol_frame_m",
        "payload_to_tag_offset_m",
        "anchor_positions_in_vtol_frame_m",
    }
    assert config.sensor_offsets.payload_to_tag_offset_m == pytest.approx((0.012, -0.006, 0.09))
    assert config.sensor_offsets.tag_height_m == pytest.approx(-0.06)
    front_left = config.sensor_offsets.anchors_by_id["plane-anchor-front-left"]
    assert (front_left.x, front_left.y, front_left.z) == pytest.approx((0.0, 0.3, -0.1))
    front_right = config.sensor_offsets.anchors_by_id["plane-anchor-front-right"]
    assert (front_right.x, front_right.y, front_right.z) == pytest.approx((0.0, -0.3, -0.1))
    back = config.sensor_offsets.anchors_by_id["plane-anchor-back"]
    assert (back.x, back.y, back.z) == pytest.approx((0.2, 0.0, -0.07))
    assert config.manual.uwb_target_ids_override is None
    assert "targets" not in config.manual.uwb_overrides
    assert config.manual.anchor_id_by_target_id == {
        3: "plane-anchor-front-left",
        4: "plane-anchor-front-right",
        5: "plane-anchor-back",
    }


def test_payload_uwb_target_list_is_owned_by_the_sdf():
    config = ManualPayloadTrilaterationConfiguration.from_file(CONFIG_PATH)
    payload_sdf = ET.parse(ROOT / "simulation" / "models" / "payload" / "model.sdf").getroot()
    uwb = payload_sdf.find(".//plugin[@name='d3k_sim::D3kNodeSystem']/nvs/uwb")

    assert uwb is not None
    assert [int(value.strip()) for value in (uwb.findtext("targets") or "").split(",")] == [2, 3, 4, 5]
    assert config.manual.uwb_target_ids_override is None
    assert "targets" not in config.manual.uwb_overrides


def test_configuration_keeps_ekf_tuning_separate_from_sensor_offsets():
    document = json.loads(CONFIG_PATH.read_text(encoding="utf-8"))
    config = ManualPayloadTrilaterationConfiguration.from_file(CONFIG_PATH)

    assert set(document["ekf"]) == {
        "range_std_m",
        "acceleration_noise_std_m_s2",
        "initial_velocity_std_m_s",
        "max_range_age_us",
        "initialization_window_us",
        "max_initialization_residual_m",
        "outlier_gate_sigma",
        "motion",
    }
    assert set(document["ekf"]["motion"]) == {
        "body_velocity_model_std_m_s",
        "angular_acceleration_noise_std_rad_s2",
        "initial_yaw_rate_std_rad_s",
        "minimum_translation_observability_chi2",
    }
    assert not set(document["ekf"]).intersection(document["sensor_offsets"])
    assert config.ekf.range_std_m == pytest.approx(0.03)
    assert config.ekf.acceleration_noise_std_m_s2 == pytest.approx(0.1)
    assert config.ekf.initial_velocity_std_m_s == pytest.approx(0.5)
    assert config.ekf.max_range_age_us == 250_000
    assert config.ekf.initialization_window_us == 250_000
    assert config.ekf.max_initialization_residual_m == pytest.approx(0.12)
    assert config.ekf.outlier_gate_sigma == pytest.approx(5.0)
    assert config.ekf.body_velocity_model_std_m_s == pytest.approx(0.1)
    assert config.ekf.angular_acceleration_noise_std_rad_s2 == pytest.approx(0.7)
    assert config.ekf.initial_yaw_rate_std_rad_s == pytest.approx(0.5)
    assert config.ekf.minimum_translation_observability_chi2 == pytest.approx(11.83)


def test_configuration_reports_invalid_ekf_values_in_ekf_section(tmp_path):
    document = json.loads(CONFIG_PATH.read_text(encoding="utf-8"))
    document["ekf"]["acceleration_noise_std_m_s2"] = 0.0
    path = tmp_path / "bad-ekf-config.json"
    path.write_text(json.dumps(document), encoding="utf-8")

    with pytest.raises(ValueError, match=r"ekf\.acceleration_noise_std_m_s2"):
        ManualPayloadTrilaterationConfiguration.from_file(path)


def test_configuration_rejects_payload_to_tag_offset_that_is_not_a_3d_vector(tmp_path):
    document = json.loads(CONFIG_PATH.read_text(encoding="utf-8"))
    document["sensor_offsets"]["payload_to_tag_offset_m"] = [0.012, -0.006]
    path = tmp_path / "bad-payload-offset.json"
    path.write_text(json.dumps(document), encoding="utf-8")

    with pytest.raises(ValueError, match=r"sensor_offsets\.payload_to_tag_offset_m must contain exactly three coordinates"):
        ManualPayloadTrilaterationConfiguration.from_file(path)


def test_configuration_rejects_anchor_position_that_is_not_a_3d_vector(tmp_path):
    document = json.loads(CONFIG_PATH.read_text(encoding="utf-8"))
    document["sensor_offsets"]["anchor_positions_in_vtol_frame_m"]["plane-anchor-back"] = [0.1, 0.2]
    path = tmp_path / "bad-anchor-position.json"
    path.write_text(json.dumps(document), encoding="utf-8")

    with pytest.raises(ValueError, match="must contain exactly three coordinates"):
        ManualPayloadTrilaterationConfiguration.from_file(path)


def test_configuration_rejects_anchor_mapping_that_does_not_match_anchor_positions(tmp_path):
    document = json.loads(CONFIG_PATH.read_text(encoding="utf-8"))
    document["uwb"]["anchor_id_by_target_id"]["5"] = "unknown-anchor"
    path = tmp_path / "bad-config.json"
    path.write_text(json.dumps(document), encoding="utf-8")

    with pytest.raises(ValueError, match="must exactly match"):
        ManualPayloadTrilaterationConfiguration.from_file(path)


def test_payload_to_tag_offset_matches_the_payload_sdf_link():
    config = ManualPayloadTrilaterationConfiguration.from_file(CONFIG_PATH)
    payload_sdf = ET.parse(ROOT / "simulation" / "models" / "payload" / "model.sdf").getroot()
    tag_link = payload_sdf.find(".//link[@name='d3k_center_antenna']")
    assert tag_link is not None
    tag_pose = tag_link.find("pose")
    assert tag_pose is not None
    tag_coordinates = [float(value) for value in (tag_pose.text or "").split()[:3]]
    assert config.sensor_offsets.payload_to_tag_offset_m == pytest.approx(tag_coordinates)

def test_configured_vtol_frame_positions_match_restored_simulation_sdf():
    config = ManualPayloadTrilaterationConfiguration.from_file(CONFIG_PATH)
    simulation_world = ET.parse(ROOT / "simulation" / "worlds" / "payload_manual_trilateration.sdf").getroot()
    vtol_world = ET.parse(ROOT / "simulation" / "worlds" / "runway_vtol_faruco.sdf").getroot()

    vtol_include = next(
        include for include in vtol_world.findall(".//include")
        if include.findtext("uri") == "model://vtol"
    )
    vtol_pose = [float(value) for value in (vtol_include.findtext("pose") or "").split()]
    assert len(vtol_pose) == 6
    vtol_x, vtol_y, vtol_z, roll, pitch, yaw = vtol_pose
    assert roll == pytest.approx(0.0)
    assert pitch == pytest.approx(0.0)

    def world_to_vtol(position):
        dx = position[0] - vtol_x
        dy = position[1] - vtol_y
        dz = position[2] - vtol_z
        cosine = math.cos(yaw)
        sine = math.sin(yaw)
        return (
            cosine * dx + sine * dy,
            -sine * dx + cosine * dy,
            dz,
        )

    fixtures = {
        "plane-anchor-front-left": ("uwb_anchor_3", 3),
        "plane-anchor-front-right": ("uwb_anchor_4", 4),
        "plane-anchor-back": ("uwb_anchor_5", 5),
    }
    for anchor_id, (model_name, device_id) in fixtures.items():
        model = simulation_world.find(f".//model[@name='{model_name}']")
        assert model is not None
        world_position = [
            float(value)
            for value in (model.findtext("pose") or "").split()[:3]
        ]
        expected_vtol = world_to_vtol(world_position)
        anchor = config.sensor_offsets.anchors_by_id[anchor_id]
        assert (anchor.x, anchor.y, anchor.z) == pytest.approx(expected_vtol, abs=1e-9)
        assert model.findtext(".//plugin/nvs/uwb/device_id") == str(device_id)

    payload_include = next(
        include for include in simulation_world.findall(".//include")
        if include.findtext("uri") == "model://payload"
    )
    payload_world_pose = [
        float(value)
        for value in (payload_include.findtext("pose") or "").split()[:3]
    ]
    payload_chassis_in_vtol = world_to_vtol(payload_world_pose)
    document = json.loads(CONFIG_PATH.read_text(encoding="utf-8"))
    assert document["sensor_offsets"]["payload_chassis_origin_z_in_vtol_frame_m"] == pytest.approx(
        payload_chassis_in_vtol[2]
    )
