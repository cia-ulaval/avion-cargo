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

nvidia_egl=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
if [[ -z ${LIBGL_ALWAYS_SOFTWARE+x} && -c /dev/nvidia0 && -r "$nvidia_egl" ]]; then
    export LIBGL_ALWAYS_SOFTWARE=0
    export __EGL_VENDOR_LIBRARY_FILENAMES=${__EGL_VENDOR_LIBRARY_FILENAMES:-$nvidia_egl}
fi

exec "$python" -m simulation.gazebo_benchmark_runner "$@"
