#!/usr/bin/env bash
# Exercise only the simulated chassis. No serial or GPIO devices, radio plugins, display or network.
set -euo pipefail

cd "$(dirname "${BASH_SOURCE[0]}")/.."
python="${PYTHON:-.venv/bin/python}"
if [[ ! -x "$python" ]]; then
  python=python3
fi
loguru_path=$("$python" -c 'import loguru, pathlib; print(pathlib.Path(loguru.__file__).parent)')
mounts=(--mount "type=bind,src=$loguru_path,dst=/bench/src/loguru,readonly")
for file in src/payload src/shared/contracts src/shared/infrastructure/configuration.py \
  tests/payload/integration simulation/config/main_payload_config.json \
  simulation/worlds/payload_manual.sdf simulation/models/payload/model.sdf; do
  mounts+=(--mount "type=bind,src=$PWD/$file,dst=/bench/$file,readonly")
done

exec docker run --rm --pull=never --init --network=none --cap-drop=ALL \
  "${mounts[@]}" --workdir /bench --entrypoint /usr/bin/python3 \
  -e PYTHONPATH=/bench/src -e RUN_GAZEBO_MOTION=1 -e PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 \
  avion-cargo-dev:ubuntu24.04 -B -m pytest -p no:cacheprovider -q --tb=short \
  tests/payload/integration/test_gazebo_motion.py
