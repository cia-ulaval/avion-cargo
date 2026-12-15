#!/usr/bin/env bash
set -eo pipefail

cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."
python=.venv/bin/python
if [[ ! -x "$python" ]]; then
    python=python3
fi

# ROS also provides the Gazebo Python bindings in the development image.
if [[ -r /opt/ros/jazzy/setup.bash ]]; then
    source /opt/ros/jazzy/setup.bash
fi

exec "$python" -m simulation.gazebo_benchmark_runner "$@"
