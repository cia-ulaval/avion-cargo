from __future__ import annotations

import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from payload.domain.imu.mount import ImuMount
from payload.domain.positioning.range_motion_eskf import RangeMotionErrorStateKalmanFilter
from payload.infrastructure.configuration import (
    PayloadRuntimeConfigurationValidation,
    WheelConfiguration,
    parse_payload_runtime_fields,
)
from payload.infrastructure.imu.configuration import ImuConfiguration
from shared.contracts.geometry import Position
from shared.infrastructure.configuration import integer


@dataclass(frozen=True, slots=True)
class ManualPayloadControlConfiguration(PayloadRuntimeConfigurationValidation):
    """Manual-controller settings scoped to the trilateration application."""

    payload_id: str
    uart_device: str
    controller_peer_id: int
    anchor_id_by_target_id: dict[int, str]
    wheels: tuple[WheelConfiguration, ...] = ()
    uwb_role: str | None = None
    uwb_target_ids_override: tuple[int, ...] | None = None
    uwb_period_ms: int | None = None
    uwb_timeout_ms: int | None = None
    uwb_retries: int | None = None
    baudrate: int = 460800
    ready_timeout_s: float = 10.0
    imu: ImuConfiguration | None = None

    @classmethod
    def from_file(cls, path: str | Path) -> "ManualPayloadControlConfiguration":
        raw, common_fields = parse_payload_runtime_fields(
            path,
            ranging_section="ranging",
            anchor_mapping_key="anchor_by_target_id",
        )
        config = cls(**common_fields, controller_peer_id=raw.get("controller_peer_id"))
        config.validate()
        return config

    def validate(self) -> None:
        self.validate_common()
        integer(self.controller_peer_id, "controller_peer_id", minimum=1, maximum=65534)


@dataclass(frozen=True, slots=True)
class PositioningGeometryConfiguration:
    """Payload and ranging-reference geometry in the VTOL frame."""

    anchor_positions_by_id: dict[str, Position]
    tag_offset_in_chassis_frame_m: tuple[float, float, float]
    tag_height_m: float


@dataclass(frozen=True, slots=True)
class StateEstimateBiasBoundsConfiguration:
    """Explicit bounds on systematic error in the published chassis state."""

    position_bias_bound_m: tuple[float, float]
    yaw_bias_bound_rad: float

    @classmethod
    def from_mapping(cls, raw: Any) -> "StateEstimateBiasBoundsConfiguration":
        section = "state_estimation.bias_bounds"
        if not isinstance(raw, dict):
            raise ValueError(f"{section} must be an object with explicit bias bounds")

        position = raw.get("position_bias_bound_m")
        if not isinstance(position, (list, tuple)) or len(position) != 2:
            raise ValueError(f"{section}.position_bias_bound_m must contain x and y bounds")
        position_bounds = tuple(
            _non_negative_float(value, f"{section}.position_bias_bound_m[{index}]")
            for index, value in enumerate(position)
        )
        yaw_bound = _non_negative_float(raw.get("yaw_bias_bound_rad"), f"{section}.yaw_bias_bound_rad")
        return cls(position_bias_bound_m=position_bounds, yaw_bias_bound_rad=yaw_bound)


@dataclass(frozen=True, slots=True)
class RangeMotionEskfConfiguration:
    """Tuning parameters for joint range and translation-motion estimation."""

    range_std_m: float
    acceleration_noise_std_m_s2: float
    initial_velocity_std_m_s: float
    max_range_age_us: int
    initialization_window_us: int
    max_initialization_residual_m: float
    outlier_gate_sigma: float
    body_velocity_model_std_m_s: float
    angular_acceleration_noise_std_rad_s2: float
    initial_yaw_rate_std_rad_s: float
    minimum_translation_observability_chi2: float
    imu_acceleration_noise_std_m_s2: float
    imu_gyroscope_noise_std_rad_s: float
    magnetometer_heading_noise_std_rad: float
    magnetometer_norm_relative_tolerance: float
    tilt_compensation: bool = False

    @classmethod
    def from_mapping(cls, raw: Any) -> "RangeMotionEskfConfiguration":
        if not isinstance(raw, dict):
            raise ValueError("state_estimation.ekf must be an object")

        motion = raw.get("motion", {})
        imu = raw.get("imu", {})
        if not isinstance(imu, dict):
            raise ValueError("state_estimation.ekf.imu must be an object")
        tilt = imu.get("tilt_compensation", False)
        if not isinstance(tilt, bool):
            raise ValueError("state_estimation.ekf.imu.tilt_compensation must be a boolean")
        if not isinstance(motion, dict):
            raise ValueError("state_estimation.ekf.motion must be an object")

        return cls(
            range_std_m=_positive_float(raw, "range_std_m", section="state_estimation.ekf", default=0.02),
            acceleration_noise_std_m_s2=_positive_float(
                raw, "acceleration_noise_std_m_s2", section="state_estimation.ekf", default=0.7
            ),
            initial_velocity_std_m_s=_positive_float(
                raw, "initial_velocity_std_m_s", section="state_estimation.ekf", default=0.5
            ),
            max_range_age_us=_positive_integer(
                raw, "max_range_age_us", section="state_estimation.ekf", default=250_000
            ),
            initialization_window_us=_positive_integer(
                raw, "initialization_window_us", section="state_estimation.ekf", default=250_000
            ),
            max_initialization_residual_m=_positive_float(
                raw, "max_initialization_residual_m", section="state_estimation.ekf", default=0.12
            ),
            outlier_gate_sigma=_positive_float(raw, "outlier_gate_sigma", section="state_estimation.ekf", default=5.0),
            body_velocity_model_std_m_s=_positive_float(
                motion, "body_velocity_model_std_m_s", section="state_estimation.ekf.motion", default=0.05
            ),
            angular_acceleration_noise_std_rad_s2=_positive_float(
                motion,
                "angular_acceleration_noise_std_rad_s2",
                section="state_estimation.ekf.motion",
                default=0.7,
            ),
            initial_yaw_rate_std_rad_s=_positive_float(
                motion, "initial_yaw_rate_std_rad_s", section="state_estimation.ekf.motion", default=0.5
            ),
            minimum_translation_observability_chi2=_positive_float(
                motion,
                "minimum_translation_observability_chi2",
                section="state_estimation.ekf.motion",
                default=11.83,
            ),
            tilt_compensation=tilt,
            imu_acceleration_noise_std_m_s2=_positive_float(
                imu, "acceleration_noise_std_m_s2", section="state_estimation.ekf.imu", default=0.25
            ),
            imu_gyroscope_noise_std_rad_s=_positive_float(
                imu, "gyroscope_noise_std_rad_s", section="state_estimation.ekf.imu", default=0.03
            ),
            magnetometer_heading_noise_std_rad=_positive_float(
                imu, "magnetometer_heading_noise_std_rad", section="state_estimation.ekf.imu", default=0.2
            ),
            magnetometer_norm_relative_tolerance=_positive_float(
                imu, "magnetometer_norm_relative_tolerance", section="state_estimation.ekf.imu", default=0.35
            ),
        )

    def filter_kwargs(self) -> dict[str, float | int]:
        """Return only the ESKF tuning values accepted by the filter."""
        return {
            "range_std_m": self.range_std_m,
            "acceleration_noise_std_m_s2": self.acceleration_noise_std_m_s2,
            "initial_velocity_std_m_s": self.initial_velocity_std_m_s,
            "max_range_age_us": self.max_range_age_us,
            "initialization_window_us": self.initialization_window_us,
            "max_initialization_residual_m": self.max_initialization_residual_m,
            "outlier_gate_sigma": self.outlier_gate_sigma,
            "body_velocity_model_std_m_s": self.body_velocity_model_std_m_s,
            "angular_acceleration_noise_std_rad_s2": self.angular_acceleration_noise_std_rad_s2,
            "initial_yaw_rate_std_rad_s": self.initial_yaw_rate_std_rad_s,
            "minimum_translation_observability_chi2": self.minimum_translation_observability_chi2,
            "tilt_compensation": self.tilt_compensation,
            "imu_acceleration_noise_std_m_s2": self.imu_acceleration_noise_std_m_s2,
            "imu_gyroscope_noise_std_rad_s": self.imu_gyroscope_noise_std_rad_s,
            "magnetometer_heading_noise_std_rad": self.magnetometer_heading_noise_std_rad,
            "magnetometer_norm_relative_tolerance": self.magnetometer_norm_relative_tolerance,
        }


@dataclass(frozen=True, slots=True)
class StateEstimationConfiguration:
    """Configuration owned by the payload state-estimation subsystem."""

    geometry: PositioningGeometryConfiguration
    ekf: RangeMotionEskfConfiguration
    bias_bounds: StateEstimateBiasBoundsConfiguration


@dataclass(frozen=True, slots=True)
class ManualPayloadTrilaterationConfiguration:
    manual: ManualPayloadControlConfiguration
    state_estimation: StateEstimationConfiguration

    @classmethod
    def from_file(cls, path: str | Path) -> "ManualPayloadTrilaterationConfiguration":
        document = json.loads(Path(path).read_text(encoding="utf-8"))
        if not isinstance(document, dict):
            raise ValueError("configuration root must be an object")

        manual = ManualPayloadControlConfiguration.from_file(path)
        state_estimation_raw = document.get("state_estimation")
        if not isinstance(state_estimation_raw, dict):
            raise ValueError("state_estimation must be an object")

        geometry = _parse_geometry(state_estimation_raw.get("geometry"))
        expected_anchor_ids = set(manual.anchor_id_by_target_id.values())
        if set(geometry.anchor_positions_by_id) != expected_anchor_ids:
            raise ValueError(
                "state_estimation.geometry.anchors_in_vtol_frame_m IDs "
                "must exactly match ranging.anchor_by_target_id values"
            )

        ekf = RangeMotionEskfConfiguration.from_mapping(state_estimation_raw.get("ekf"))
        bias_bounds = StateEstimateBiasBoundsConfiguration.from_mapping(state_estimation_raw.get("bias_bounds"))
        state_estimation = StateEstimationConfiguration(
            geometry=geometry,
            ekf=ekf,
            bias_bounds=bias_bounds,
        )
        config = cls(manual=manual, state_estimation=state_estimation)

        # Validate anchor observability and all filter parameters at startup.
        config.create_estimator()
        return config

    def create_estimator(self) -> RangeMotionErrorStateKalmanFilter:
        """Use the same geometry and IMU mounting for validation and operation."""
        geometry = self.state_estimation.geometry
        return RangeMotionErrorStateKalmanFilter(
            geometry.anchor_positions_by_id,
            tag_height_m=geometry.tag_height_m,
            payload_to_tag_offset_xy_m=geometry.tag_offset_in_chassis_frame_m[:2],
            imu_mount=self.manual.imu.mount if self.manual.imu is not None else ImuMount(),
            **self.state_estimation.ekf.filter_kwargs(),
        )


def _parse_geometry(raw: Any) -> PositioningGeometryConfiguration:
    if not isinstance(raw, dict):
        raise ValueError("state_estimation.geometry must be an object")

    tag_offset = _finite_offset_vector(
        raw.get("tag_offset_in_chassis_frame_m"),
        "state_estimation.geometry.tag_offset_in_chassis_frame_m",
    )
    chassis_z = raw.get("chassis_origin_z_in_vtol_frame_m")
    if isinstance(chassis_z, bool) or not isinstance(chassis_z, (int, float)) or not math.isfinite(chassis_z):
        raise ValueError("state_estimation.geometry.chassis_origin_z_in_vtol_frame_m " "must be finite numeric height")

    anchors_raw = raw.get("anchors_in_vtol_frame_m")
    if not isinstance(anchors_raw, dict) or len(anchors_raw) < 3:
        raise ValueError("state_estimation.geometry.anchors_in_vtol_frame_m " "must define at least three anchors")

    anchors: dict[str, Position] = {}
    for anchor_id, value in anchors_raw.items():
        if not isinstance(anchor_id, str) or not anchor_id:
            raise ValueError("anchor IDs must be non-empty strings")
        x, y, z = _finite_offset_vector(
            value,
            f"state_estimation.geometry.anchors_in_vtol_frame_m.{anchor_id}",
        )
        anchors[anchor_id] = Position(x, y, z)

    tag_height = float(chassis_z) + tag_offset[2]
    if not math.isfinite(tag_height):
        raise ValueError("derived tag height must be finite")

    return PositioningGeometryConfiguration(
        anchor_positions_by_id=anchors,
        tag_offset_in_chassis_frame_m=tag_offset,
        tag_height_m=tag_height,
    )


def _finite_offset_vector(value: Any, name: str) -> tuple[float, float, float]:
    if not isinstance(value, (list, tuple)) or len(value) != 3:
        raise ValueError(f"{name} must contain exactly three coordinates")
    if any(
        isinstance(component, bool) or not isinstance(component, (int, float)) or not math.isfinite(component)
        for component in value
    ):
        raise ValueError(f"{name} must contain three finite numeric coordinates")
    return tuple(float(component) for component in value)


def _non_negative_float(value: Any, name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value < 0.0:
        raise ValueError(f"{name} must be finite and non-negative")
    return float(value)


def _positive_float(
    document: dict[str, Any],
    key: str,
    *,
    section: str,
    default: float,
) -> float:
    value = document.get(key, default)
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
        raise ValueError(f"{section}.{key} must be finite and positive")
    return float(value)


def _positive_integer(
    document: dict[str, Any],
    key: str,
    *,
    section: str,
    default: int,
) -> int:
    value = document.get(key, default)
    if isinstance(value, bool) or not isinstance(value, int) or value <= 0:
        raise ValueError(f"{section}.{key} must be a positive integer")
    return value
