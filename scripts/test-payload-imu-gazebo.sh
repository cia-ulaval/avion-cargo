#!/usr/bin/env bash
# Run the spinning IMU fixture with the project ROS bridge, no display, UART or external network.
set -euo pipefail

cd "$(dirname "${BASH_SOURCE[0]}")/.."
python="${PYTHON:-.venv/bin/python}"
if [[ ! -x "$python" ]]; then
  python=python3
fi
loguru_path=$("$python" -c 'import loguru, pathlib; print(pathlib.Path(loguru.__file__).parent)')
mounts=(--mount "type=bind,src=$loguru_path,dst=/bench/src/loguru,readonly")
for file in src/payload tests/payload/integration/test_gazebo_imu_mount.py \
  docker/launchers/avion-payload-imu-bridge simulation/models/payload/model.sdf \
  simulation/config/payload_manual_trilateration_config.json simulation/worlds/payload_manual_trilateration.sdf; do
  mounts+=(--mount "type=bind,src=$PWD/$file,dst=/bench/$file,readonly")
done

exec docker run --rm --pull=never --init --network=none --cap-drop=ALL \
  "${mounts[@]}" --workdir /bench --entrypoint /bin/bash \
  -e PYTHONPATH=/bench/src -e RUN_GAZEBO_IMU=1 -e PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 \
  avion-cargo-dev:ubuntu24.04 -ec '
  source /opt/ros/jazzy/setup.bash
  unset ROS_LOCALHOST_ONLY
  export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
  exec /usr/bin/python3 -B -m pytest -p no:cacheprovider -q -s --tb=short tests/payload/integration/test_gazebo_imu_mount.py'
