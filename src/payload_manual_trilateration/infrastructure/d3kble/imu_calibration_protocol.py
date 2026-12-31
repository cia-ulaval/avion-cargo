from __future__ import annotations

from typing import Any

from payload.domain.imu.calibration import ImuCalibrationRequest, ImuCalibrationResult, ImuCalibrationState

PROTOCOL_NAME = "payload-imu-calibration"
PROTOCOL_VERSION = 1


def encode_calibration_request(request: ImuCalibrationRequest) -> dict[str, Any]:
    return {
        "protocol": PROTOCOL_NAME,
        "version": PROTOCOL_VERSION,
        "type": "request",
        "request_id": request.request_id,
        "operator_confirmed_stationary": request.operator_confirmed_stationary,
    }


def decode_calibration_request(payload: Any) -> ImuCalibrationRequest:
    if not isinstance(payload, dict):
        raise ValueError("IMU calibration request must be an object")
    expected = {"protocol", "version", "type", "request_id", "operator_confirmed_stationary"}
    if set(payload) != expected:
        raise ValueError("IMU calibration request has unexpected or missing fields")
    version = payload.get("version")
    if (
        payload.get("protocol") != PROTOCOL_NAME
        or isinstance(version, bool)
        or not isinstance(version, int)
        or version != PROTOCOL_VERSION
    ):
        raise ValueError("unsupported IMU calibration protocol")
    if payload.get("type") != "request":
        raise ValueError("unsupported IMU calibration request type")
    confirmed_stationary = payload.get("operator_confirmed_stationary")
    if not isinstance(confirmed_stationary, bool):
        raise ValueError("operator_confirmed_stationary must be a boolean")
    return ImuCalibrationRequest(payload.get("request_id"), confirmed_stationary)


def encode_calibration_accepted(request_id: str) -> dict[str, Any]:
    return {
        "protocol": PROTOCOL_NAME,
        "version": PROTOCOL_VERSION,
        "type": "status",
        "request_id": request_id,
        "state": "accepted",
        "message": "Calibration request accepted by the payload.",
    }


def encode_calibration_status(
    request_id: str,
    state: ImuCalibrationState,
    *,
    message: str | None = None,
    result: ImuCalibrationResult | None = None,
) -> dict[str, Any]:
    payload: dict[str, Any] = {
        "protocol": PROTOCOL_NAME,
        "version": PROTOCOL_VERSION,
        "type": "status",
        "request_id": request_id,
        "state": state,
    }
    if message is not None:
        payload["message"] = message
    if result is not None:
        payload["result"] = {
            "elapsed_seconds": result.elapsed_seconds,
            "magnetometer_accuracy": result.magnetometer_accuracy,
            "calibration_data_saved": result.calibration_data_saved,
        }
    return payload
