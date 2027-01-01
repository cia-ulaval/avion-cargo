from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Literal, TypeAlias

from payload.domain.imu.mount import ImuMount


@dataclass(frozen=True, slots=True)
class ImuReportRates:
    accelerometer_hz: int = 100
    gyroscope_hz: int = 100
    magnetometer_hz: int = 50


@dataclass(frozen=True, slots=True)
class GazeboImuConfiguration:
    type: Literal["gazebo"]
    inertial_topic: str
    magnetic_field_topic: str
    reports: ImuReportRates
    mount: ImuMount = ImuMount()


@dataclass(frozen=True, slots=True)
class Bno085ImuConfiguration:
    type: Literal["bno085"]
    address: int = 0x4A
    i2c_frequency_hz: int = 400_000
    reports: ImuReportRates = ImuReportRates()
    mount: ImuMount = ImuMount()


ImuConfiguration: TypeAlias = GazeboImuConfiguration | Bno085ImuConfiguration


def parse_imu_configuration(raw: Any, *, section: str = "imu") -> ImuConfiguration | None:
    """Parse a provider-specific IMU configuration shared by payload entry points."""
    if raw is None:
        return None
    if not isinstance(raw, dict):
        raise ValueError(f"{section} must be an object")

    imu_type = raw.get("type")
    if imu_type not in {"gazebo", "bno085"}:
        raise ValueError(f"{section}.type must be 'gazebo' or 'bno085'")

    reports_raw = raw.get("reports_hz", {})
    if not isinstance(reports_raw, dict):
        raise ValueError(f"{section}.reports_hz must be an object")
    reports = ImuReportRates(
        accelerometer_hz=_rate(reports_raw, "accelerometer", 100, section),
        gyroscope_hz=_rate(reports_raw, "gyroscope", 100, section),
        magnetometer_hz=_rate(reports_raw, "magnetometer", 50, section),
    )
    unexpected_report_keys = reports_raw.keys() - {"accelerometer", "gyroscope", "magnetometer"}
    if unexpected_report_keys:
        raise ValueError(f"{section}.reports_hz has unsupported field(s): {', '.join(sorted(unexpected_report_keys))}")

    mount = _parse_mount(raw["mount"], f"{section}.mount") if "mount" in raw else ImuMount()
    provider_field = "topics" if imu_type == "gazebo" else "i2c"
    unexpected = raw.keys() - {"type", provider_field, "reports_hz", "mount"}
    if unexpected:
        raise ValueError(f"{section} has unsupported field(s): {', '.join(sorted(unexpected))}")
    if imu_type == "gazebo":
        topics = raw.get("topics")
        if not isinstance(topics, dict):
            raise ValueError(f"{section}.topics must be an object")
        if topics.keys() - {"inertial", "magnetic_field"}:
            raise ValueError(f"{section}.topics contains unsupported fields")
        inertial = topics.get("inertial")
        magnetic = topics.get("magnetic_field")
        if not isinstance(inertial, str) or not inertial.strip():
            raise ValueError(f"{section}.topics.inertial must be a non-empty string")
        if not isinstance(magnetic, str) or not magnetic.strip():
            raise ValueError(f"{section}.topics.magnetic_field must be a non-empty string")
        return GazeboImuConfiguration("gazebo", inertial, magnetic, reports, mount)

    i2c = raw.get("i2c", {})
    if not isinstance(i2c, dict):
        raise ValueError(f"{section}.i2c must be an object")
    if i2c.keys() - {"address", "frequency_hz"}:
        raise ValueError(f"{section}.i2c contains unsupported fields")
    address_raw = i2c.get("address", "0x4A")
    try:
        address = int(address_raw, 0) if isinstance(address_raw, str) else int(address_raw)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{section}.i2c.address must be an integer or hexadecimal string") from exc
    if isinstance(address_raw, bool) or address not in {0x4A, 0x4B}:
        raise ValueError(f"{section}.i2c.address must be 0x4A or 0x4B")
    frequency = i2c.get("frequency_hz", 400_000)
    if isinstance(frequency, bool) or not isinstance(frequency, int) or not 10_000 <= frequency <= 1_000_000:
        raise ValueError(f"{section}.i2c.frequency_hz must be an integer in [10000, 1000000]")
    return Bno085ImuConfiguration("bno085", address, frequency, reports, mount)


def _parse_mount(raw: Any, section: str) -> ImuMount:
    if not isinstance(raw, dict):
        raise ValueError(f"{section} must be an object")
    unexpected = raw.keys() - {"position_m", "rpy_rad"}
    if unexpected:
        raise ValueError(f"{section} has unsupported field(s): {', '.join(sorted(unexpected))}")
    for key in ("position_m", "rpy_rad"):
        if not isinstance(raw.get(key), list):
            raise ValueError(f"{section}.{key} must be an array of three numbers")
    try:
        return ImuMount(position_m=tuple(raw["position_m"]), rpy_rad=tuple(raw["rpy_rad"]))
    except ValueError as exc:
        raise ValueError(f"{section}.{exc}") from exc


def _rate(raw: dict[str, Any], key: str, default: int, section: str) -> int:
    value = raw.get(key, default)
    if isinstance(value, bool) or not isinstance(value, int) or not 1 <= value <= 1000:
        raise ValueError(f"{section}.reports_hz.{key} must be an integer in [1, 1000]")
    return value
