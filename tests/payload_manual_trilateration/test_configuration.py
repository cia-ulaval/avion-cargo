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

    assert set(document["ranging"]) == {"anchor_by_target_id"}
    assert set(document["state_estimation"]["geometry"]) == {
        "chassis_origin_z_in_vtol_frame_m",
        "tag_offset_in_chassis_frame_m",
        "anchors_in_vtol_frame_m",
    }
    assert config.state_estimation.geometry.tag_offset_in_chassis_frame_m == pytest.approx((0.012, -0.006, 0.09))
    assert config.state_estimation.geometry.tag_height_m == pytest.approx(-0.06)
    front_left = config.state_estimation.geometry.anchor_positions_by_id["plane-anchor-front-left"]
    assert (front_left.x, front_left.y, front_left.z) == pytest.approx((0.0, 0.3, -0.1))
    front_right = config.state_estimation.geometry.anchor_positions_by_id["plane-anchor-front-right"]
    assert (front_right.x, front_right.y, front_right.z) == pytest.approx((0.0, -0.3, -0.1))
    back = config.state_estimation.geometry.anchor_positions_by_id["plane-anchor-back"]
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


def test_configuration_groups_state_estimation_concerns():
    document = json.loads(CONFIG_PATH.read_text(encoding="utf-8"))
    config = ManualPayloadTrilaterationConfiguration.from_file(CONFIG_PATH)

    assert set(document["state_estimation"]["ekf"]) == {
        "range_std_m",
        "acceleration_noise_std_m_s2",
        "initial_velocity_std_m_s",
        "max_range_age_us",
        "initialization_window_us",
        "max_initialization_residual_m",
        "outlier_gate_sigma",
        "motion",
        "imu",
    }
    assert set(document["state_estimation"]["ekf"]["motion"]) == {
        "body_velocity_model_std_m_s",
        "angular_acceleration_noise_std_rad_s2",
        "initial_yaw_rate_std_rad_s",
        "minimum_translation_observability_chi2",
    }
    assert set(document["state_estimation"]["ekf"]["imu"]) == {
        "acceleration_noise_std_m_s2",
        "gyroscope_noise_std_rad_s",
        "magnetometer_heading_noise_std_rad",
        "magnetometer_norm_relative_tolerance",
        "tilt_compensation",
    }
    assert set(document["state_estimation"]) == {"geometry", "ekf", "bias_bounds"}
    assert config.state_estimation.ekf.range_std_m == pytest.approx(0.03)
    assert config.state_estimation.ekf.acceleration_noise_std_m_s2 == pytest.approx(0.1)
    assert config.state_estimation.ekf.initial_velocity_std_m_s == pytest.approx(0.5)
    assert config.state_estimation.ekf.max_range_age_us == 250_000
    assert config.state_estimation.ekf.initialization_window_us == 250_000
    assert config.state_estimation.ekf.max_initialization_residual_m == pytest.approx(0.12)
    assert config.state_estimation.ekf.outlier_gate_sigma == pytest.approx(5.0)
    assert config.state_estimation.ekf.body_velocity_model_std_m_s == pytest.approx(0.1)
    assert config.state_estimation.ekf.angular_acceleration_noise_std_rad_s2 == pytest.approx(0.7)
    assert config.state_estimation.ekf.initial_yaw_rate_std_rad_s == pytest.approx(0.5)
    assert config.state_estimation.ekf.minimum_translation_observability_chi2 == pytest.approx(11.83)
    assert config.state_estimation.ekf.tilt_compensation is True
    assert config.state_estimation.ekf.imu_acceleration_noise_std_m_s2 == pytest.approx(0.25)
    assert config.state_estimation.ekf.imu_gyroscope_noise_std_rad_s == pytest.approx(0.03)
    assert config.state_estimation.ekf.magnetometer_heading_noise_std_rad == pytest.approx(0.2)
    assert config.state_estimation.ekf.magnetometer_norm_relative_tolerance == pytest.approx(0.35)


def test_configuration_reports_invalid_ekf_values_with_full_section_path(tmp_path):
    document = json.loads(CONFIG_PATH.read_text(encoding="utf-8"))
    document["state_estimation"]["ekf"]["acceleration_noise_std_m_s2"] = 0.0
    path = tmp_path / "bad-ekf-config.json"
    path.write_text(json.dumps(document), encoding="utf-8")

    with pytest.raises(ValueError, match=r"state_estimation\.ekf\.acceleration_noise_std_m_s2"):
        ManualPayloadTrilaterationConfiguration.from_file(path)


def test_configuration_requires_state_estimation_section(tmp_path):
    document = json.loads(CONFIG_PATH.read_text(encoding="utf-8"))
    del document["state_estimation"]
    path = tmp_path / "missing-state-estimation.json"
    path.write_text(json.dumps(document), encoding="utf-8")

    with pytest.raises(ValueError, match="state_estimation must be an object"):
        ManualPayloadTrilaterationConfiguration.from_file(path)


def test_configuration_rejects_tag_offset_that_is_not_a_3d_vector(tmp_path):
    document = json.loads(CONFIG_PATH.read_text(encoding="utf-8"))
    document["state_estimation"]["geometry"]["tag_offset_in_chassis_frame_m"] = [0.012, -0.006]
    path = tmp_path / "bad-payload-offset.json"
    path.write_text(json.dumps(document), encoding="utf-8")

    with pytest.raises(
        ValueError,
        match=r"state_estimation\.geometry\.tag_offset_in_chassis_frame_m must contain exactly three coordinates",
    ):
        ManualPayloadTrilaterationConfiguration.from_file(path)


def test_configuration_rejects_anchor_position_that_is_not_a_3d_vector(tmp_path):
    document = json.loads(CONFIG_PATH.read_text(encoding="utf-8"))
    document["state_estimation"]["geometry"]["anchors_in_vtol_frame_m"]["plane-anchor-back"] = [
        0.1,
        0.2,
    ]
    path = tmp_path / "bad-anchor-position.json"
    path.write_text(json.dumps(document), encoding="utf-8")

    with pytest.raises(ValueError, match="must contain exactly three coordinates"):
        ManualPayloadTrilaterationConfiguration.from_file(path)


def test_configuration_rejects_anchor_mapping_that_does_not_match_anchor_positions(tmp_path):
    document = json.loads(CONFIG_PATH.read_text(encoding="utf-8"))
    document["ranging"]["anchor_by_target_id"]["5"] = "unknown-anchor"
    path = tmp_path / "bad-config.json"
    path.write_text(json.dumps(document), encoding="utf-8")

    with pytest.raises(ValueError, match="must exactly match"):
        ManualPayloadTrilaterationConfiguration.from_file(path)


def test_tag_offset_in_chassis_frame_matches_the_payload_sdf_link():
    config = ManualPayloadTrilaterationConfiguration.from_file(CONFIG_PATH)
    payload_sdf = ET.parse(ROOT / "simulation" / "models" / "payload" / "model.sdf").getroot()
    tag_link = payload_sdf.find(".//link[@name='d3k_center_antenna']")
    assert tag_link is not None
    tag_pose = tag_link.find("pose")
    assert tag_pose is not None
    tag_coordinates = [float(value) for value in (tag_pose.text or "").split()[:3]]
    assert config.state_estimation.geometry.tag_offset_in_chassis_frame_m == pytest.approx(tag_coordinates)


@pytest.mark.parametrize("sensor_name", ["payload_imu", "payload_magnetometer"])
def test_imu_mount_matches_the_sensor_pose_relative_to_the_chassis(sensor_name):
    config = ManualPayloadTrilaterationConfiguration.from_file(CONFIG_PATH)
    mount = config.manual.imu.mount
    payload_sdf = ET.parse(ROOT / "simulation" / "models" / "payload" / "model.sdf").getroot()
    pose = payload_sdf.find(f".//link[@name='chassis']/sensor[@name='{sensor_name}']/pose")
    assert pose is not None
    assert pose.get("relative_to", "chassis") == "chassis"
    assert pose.get("degrees", "false") == "false"
    assert mount.position_m + mount.rpy_rad == pytest.approx([float(value) for value in pose.text.split()])


def test_configured_vtol_frame_positions_match_restored_simulation_sdf():
    config = ManualPayloadTrilaterationConfiguration.from_file(CONFIG_PATH)
    simulation_world = ET.parse(ROOT / "simulation" / "worlds" / "payload_manual_trilateration.sdf").getroot()
    vtol_world = ET.parse(ROOT / "simulation" / "worlds" / "runway_vtol_faruco.sdf").getroot()

    vtol_include = next(
        include for include in vtol_world.findall(".//include") if include.findtext("uri") == "model://vtol"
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
        world_position = [float(value) for value in (model.findtext("pose") or "").split()[:3]]
        expected_vtol = world_to_vtol(world_position)
        anchor = config.state_estimation.geometry.anchor_positions_by_id[anchor_id]
        assert (anchor.x, anchor.y, anchor.z) == pytest.approx(expected_vtol, abs=1e-9)
        assert model.findtext(".//plugin/nvs/uwb/device_id") == str(device_id)

    payload_include = next(
        include for include in simulation_world.findall(".//include") if include.findtext("uri") == "model://payload"
    )
    payload_world_pose = [float(value) for value in (payload_include.findtext("pose") or "").split()[:3]]
    payload_chassis_in_vtol = world_to_vtol(payload_world_pose)
    document = json.loads(CONFIG_PATH.read_text(encoding="utf-8"))
    assert document["state_estimation"]["geometry"]["chassis_origin_z_in_vtol_frame_m"] == pytest.approx(
        payload_chassis_in_vtol[2]
    )


def test_state_estimation_groups_geometry_filter_and_bias_bounds():
    document = json.loads(CONFIG_PATH.read_text(encoding="utf-8"))
    config = ManualPayloadTrilaterationConfiguration.from_file(CONFIG_PATH)

    assert "geometry" not in document
    assert "ekf" not in document
    assert "state_estimate_bias_bounds" not in document
    assert set(document["state_estimation"]["ekf"]["imu"]) == {
        "acceleration_noise_std_m_s2",
        "gyroscope_noise_std_rad_s",
        "magnetometer_heading_noise_std_rad",
        "magnetometer_norm_relative_tolerance",
        "tilt_compensation",
    }
    assert set(document["state_estimation"]) == {"geometry", "ekf", "bias_bounds"}
    assert config.state_estimation.bias_bounds.position_bias_bound_m == pytest.approx((0.02, 0.02))
    # Until a systematic yaw-bias bound is characterized, use the full wrapped-angle bound.
    assert config.state_estimation.bias_bounds.yaw_bias_bound_rad == pytest.approx(math.pi)


def test_zero_bias_bounds_are_valid_when_explicit(tmp_path):
    document = json.loads(CONFIG_PATH.read_text(encoding="utf-8"))
    document["state_estimation"]["bias_bounds"] = {
        "position_bias_bound_m": [0.0, 0.0],
        "yaw_bias_bound_rad": 0.0,
    }
    path = tmp_path / "zero-bias-config.json"
    path.write_text(json.dumps(document), encoding="utf-8")

    config = ManualPayloadTrilaterationConfiguration.from_file(path)

    assert config.state_estimation.bias_bounds.position_bias_bound_m == (0.0, 0.0)
    assert config.state_estimation.bias_bounds.yaw_bias_bound_rad == 0.0


def test_bias_bounds_are_required_and_non_negative(tmp_path):
    document = json.loads(CONFIG_PATH.read_text(encoding="utf-8"))
    del document["state_estimation"]["bias_bounds"]["yaw_bias_bound_rad"]
    missing_path = tmp_path / "missing-bias-bound.json"
    missing_path.write_text(json.dumps(document), encoding="utf-8")

    with pytest.raises(ValueError, match="state_estimation.bias_bounds.yaw_bias_bound_rad"):
        ManualPayloadTrilaterationConfiguration.from_file(missing_path)

    document["state_estimation"]["bias_bounds"]["yaw_bias_bound_rad"] = 0.0
    document["state_estimation"]["bias_bounds"]["position_bias_bound_m"][1] = -0.01
    negative_path = tmp_path / "negative-bias-bound.json"
    negative_path.write_text(json.dumps(document), encoding="utf-8")

    with pytest.raises(ValueError, match=r"position_bias_bound_m\[1\].*non-negative"):
        ManualPayloadTrilaterationConfiguration.from_file(negative_path)


def test_trilateration_uses_the_configured_mount_for_gyro_fusion(tmp_path):
    from payload.domain.imu.measurements import GyroscopeSample
    from payload.domain.positioning.events import DistanceSample

    raw = json.loads(CONFIG_PATH.read_text())
    raw["state_estimation"]["ekf"]["imu"]["tilt_compensation"] = False
    raw["imu"]["mount"] = {"position_m": [0.05, 0, 0], "rpy_rad": [math.pi / 2, 0, 0]}
    path = tmp_path / "rotated.json"
    path.write_text(json.dumps(raw))
    config = ManualPayloadTrilaterationConfiguration.from_file(path)
    estimator = config.create_estimator()
    geometry = config.state_estimation.geometry
    for i, (name, anchor) in enumerate(geometry.anchor_positions_by_id.items()):
        distance = math.dist((0.1, 0.1, geometry.tag_height_m), (anchor.x, anchor.y, anchor.z))
        estimator.update(DistanceSample(name, distance, i, received_at_monotonic_ns=0))

    # The physical Y axis of this sensor points along the chassis Z axis.
    estimator.update_imu(GyroscopeSample(10_000_000, 1, (0, 0.4, 0)))
    assert estimator.state_vector[5] == pytest.approx(0.4, abs=0.005)


def test_tilt_compensation_is_opt_in_and_requires_a_boolean(tmp_path):
    raw = json.loads(CONFIG_PATH.read_text())
    options = raw["state_estimation"]["ekf"]["imu"]
    del options["tilt_compensation"]
    path = tmp_path / "without-tilt.json"
    path.write_text(json.dumps(raw))
    assert ManualPayloadTrilaterationConfiguration.from_file(path).state_estimation.ekf.tilt_compensation is False
    options["tilt_compensation"] = "false"
    path.write_text(json.dumps(raw))
    with pytest.raises(ValueError, match="tilt_compensation"):
        ManualPayloadTrilaterationConfiguration.from_file(path)
