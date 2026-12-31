from click.testing import CliRunner

from payload.main import main


def test_payload_cli_does_not_expose_an_imu_calibration_mode():
    result = CliRunner().invoke(main, ["--help"])

    assert result.exit_code == 0
    assert "--imu-calibrate" not in result.output
    assert "--imu-calibration-duration-s" not in result.output
