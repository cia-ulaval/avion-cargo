from __future__ import annotations

import asyncio
from pathlib import Path

import click
from loguru import logger

from payload.application.imu.calibration_service import ImuCalibrationService
from payload.composition import build_payload_application
from payload.infrastructure.configuration import PayloadRuntimeConfiguration
from payload.infrastructure.imu.bno085_sensor import Bno085Sensor
from payload.infrastructure.imu.configuration import Bno085ImuConfiguration
from shared.application import run_application


@click.command(context_settings={"help_option_names": ["-h", "--help"]})
@click.option(
    "--config",
    "config_path",
    required=True,
    type=click.Path(exists=True, dir_okay=False, path_type=Path),
    help="Path to the payload hardware/runtime JSON configuration",
)
@click.option(
    "--imu-calibrate",
    is_flag=True,
    help="Run the IMU calibration/persistence maintenance operation and exit",
)
@click.option(
    "--imu-calibration-duration-s",
    type=click.FloatRange(min=1.0, max=120.0),
    default=10.0,
    show_default=True,
    help="Duration for which BNO085 dynamic calibration collects sensor reports",
)
@logger.catch(reraise=True)
def main(config_path: Path, imu_calibrate: bool, imu_calibration_duration_s: float) -> None:
    config = PayloadRuntimeConfiguration.from_file(config_path)
    if imu_calibrate:
        if not isinstance(config.imu, Bno085ImuConfiguration):
            raise click.ClickException("--imu-calibrate requires imu.type='bno085' in the configuration")
        calibrator = Bno085Sensor(config.imu)
        result = asyncio.run(
            ImuCalibrationService(calibrator).calibrate_and_save(duration_seconds=imu_calibration_duration_s)
        )
        logger.info(
            "BNO085 calibration data saved after {:.1f}s; magnetometer accuracy={} (0=unreliable, 3=high)",
            result.elapsed_seconds,
            result.magnetometer_accuracy,
        )
        return

    application = build_payload_application(config)
    logger.info(
        "Payload {} started; connecting to plane BLE peer {}",
        config.payload_id,
        config.plane_peer_id,
    )
    try:
        asyncio.run(run_application(application))
    except KeyboardInterrupt:
        logger.info("Payload application interrupted")
    logger.info("Payload application stopped")


if __name__ == "__main__":
    main()
