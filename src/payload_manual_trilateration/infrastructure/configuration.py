from __future__ import annotations

import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from payload.domain.positioning.range_motion_eskf import RangeMotionErrorStateKalmanFilter
from payload.infrastructure.configuration import (
    PayloadRuntimeConfigurationValidation,
    WheelConfiguration,
    parse_payload_runtime_fields,
)
from shared.infrastructure.configuration import integer
from shared.contracts.geometry import Position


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

    @classmethod
    def from_file(cls, path: str | Path) -> "ManualPayloadControlConfiguration":
        raw, common_fields = parse_payload_runtime_fields(path)
        config = cls(**common_fields, controller_peer_id=raw.get("controller_peer_id"))
        config.validate()
        return config

    def validate(self) -> None:
        self.validate_common()
        integer(self.controller_peer_id, "controller_peer_id", minimum=1, maximum=65534)


@dataclass(frozen=True, slots=True)
class SensorOffsetsConfiguration:
    """Physical sensor offsets expressed in the VTOL gravity-aligned frame."""

    anchors_by_id: dict[str, Position]
    payload_to_tag_offset_m: tuple[float, float, float]
    tag_height_m: float


@dataclass(frozen=True, slots=True)
class RangeMotionEskfConfiguration:
    """Tuning parameters for joint UWB and translation-motion estimation."""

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

    @classmethod
    def from_mapping(cls, raw: Any) -> "RangeMotionEskfConfiguration":
        if not isinstance(raw, dict):
            raise ValueError("ekf must be an object")

        motion = raw.get("motion", {})
        if not isinstance(motion, dict):
            raise ValueError("ekf.motion must be an object")

        return cls(
            range_std_m=_positive_float(raw, "range_std_m", section="ekf", default=0.02),
            acceleration_noise_std_m_s2=_positive_float(
                raw, "acceleration_noise_std_m_s2", section="ekf", default=0.7
            ),
            initial_velocity_std_m_s=_positive_float(
                raw, "initial_velocity_std_m_s", section="ekf", default=0.5
            ),
            max_range_age_us=_positive_integer(
                raw, "max_range_age_us", section="ekf", default=250_000
            ),
            initialization_window_us=_positive_integer(
                raw, "initialization_window_us", section="ekf", default=250_000
            ),
            max_initialization_residual_m=_positive_float(
                raw, "max_initialization_residual_m", section="ekf", default=0.12
            ),
            outlier_gate_sigma=_positive_float(
                raw, "outlier_gate_sigma", section="ekf", default=5.0
            ),
            body_velocity_model_std_m_s=_positive_float(
                motion, "body_velocity_model_std_m_s", section="ekf.motion", default=0.05
            ),
            angular_acceleration_noise_std_rad_s2=_positive_float(
                motion, "angular_acceleration_noise_std_rad_s2", section="ekf.motion", default=0.7
            ),
            initial_yaw_rate_std_rad_s=_positive_float(
                motion, "initial_yaw_rate_std_rad_s", section="ekf.motion", default=0.5
            ),
            minimum_translation_observability_chi2=_positive_float(
                motion, "minimum_translation_observability_chi2", section="ekf.motion", default=11.83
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
        }


@dataclass(frozen=True, slots=True)
class ManualPayloadTrilaterationConfiguration:
    manual: ManualPayloadControlConfiguration
    sensor_offsets: SensorOffsetsConfiguration
    ekf: RangeMotionEskfConfiguration

    @classmethod
    def from_file(cls, path: str | Path) -> "ManualPayloadTrilaterationConfiguration":
        document = json.loads(Path(path).read_text(encoding="utf-8"))
        if not isinstance(document, dict):
            raise ValueError("configuration root must be an object")

        manual = ManualPayloadControlConfiguration.from_file(path)
        sensor_offsets = _parse_sensor_offsets(document.get("sensor_offsets"))
        expected_anchor_ids = set(manual.anchor_id_by_target_id.values())
        if set(sensor_offsets.anchors_by_id) != expected_anchor_ids:
            raise ValueError(
                "sensor_offsets.anchor_positions_in_vtol_frame_m IDs "
                "must exactly match uwb.anchor_id_by_target_id values"
            )
        ekf = RangeMotionEskfConfiguration.from_mapping(document.get("ekf"))

        config = cls(manual=manual, sensor_offsets=sensor_offsets, ekf=ekf)
        # Validate anchor observability and all filter parameters at startup.
        RangeMotionErrorStateKalmanFilter(
            config.sensor_offsets.anchors_by_id,
            tag_height_m=config.sensor_offsets.tag_height_m,
            payload_to_tag_offset_xy_m=config.sensor_offsets.payload_to_tag_offset_m[:2],
            **config.ekf.filter_kwargs(),
        )
        return config


def _parse_sensor_offsets(raw: Any) -> SensorOffsetsConfiguration:
    if not isinstance(raw, dict):
        raise ValueError("sensor_offsets must be an object")

    payload_to_tag_offset = _finite_offset_vector(
        raw.get("payload_to_tag_offset_m"),
        "sensor_offsets.payload_to_tag_offset_m",
    )
    chassis_z = raw.get("payload_chassis_origin_z_in_vtol_frame_m")
    if (
        isinstance(chassis_z, bool)
        or not isinstance(chassis_z, (int, float))
        or not math.isfinite(chassis_z)
    ):
        raise ValueError(
            "sensor_offsets.payload_chassis_origin_z_in_vtol_frame_m must be finite numeric height"
        )

    anchors_raw = raw.get("anchor_positions_in_vtol_frame_m")
    if not isinstance(anchors_raw, dict) or len(anchors_raw) < 3:
        raise ValueError(
            "sensor_offsets.anchor_positions_in_vtol_frame_m "
            "must define at least three anchors"
        )

    anchors: dict[str, Position] = {}
    for anchor_id, value in anchors_raw.items():
        if not isinstance(anchor_id, str) or not anchor_id:
            raise ValueError("anchor IDs must be non-empty strings")
        x, y, z = _finite_offset_vector(
            value,
            f"sensor_offsets.anchor_positions_in_vtol_frame_m.{anchor_id}",
        )
        anchors[anchor_id] = Position(x, y, z)

    tag_height = float(chassis_z) + payload_to_tag_offset[2]
    if not math.isfinite(tag_height):
        raise ValueError("derived tag height must be finite")

    return SensorOffsetsConfiguration(
        anchors_by_id=anchors,
        payload_to_tag_offset_m=payload_to_tag_offset,
        tag_height_m=tag_height,
    )


def _finite_offset_vector(value: Any, name: str) -> tuple[float, float, float]:
    if not isinstance(value, (list, tuple)) or len(value) != 3:
        raise ValueError(f"{name} must contain exactly three coordinates")
    if any(
        isinstance(component, bool)
        or not isinstance(component, (int, float))
        or not math.isfinite(component)
        for component in value
    ):
        raise ValueError(f"{name} must contain three finite numeric coordinates")
    return tuple(float(component) for component in value)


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
