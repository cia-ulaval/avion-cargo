#!/usr/bin/env bash
set -Eeuo pipefail

cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."
repetitions=${1:-3}
if (( $# > 1 )) || [[ ! "$repetitions" =~ ^[1-9][0-9]*$ ]]; then
    printf 'Utilisation      bash simulation/benchmark_livraison_rapide.sh [nombre de vols]\n' >&2
    exit 2
fi

set +u
source /opt/ros/jazzy/setup.bash
set -u

nvidia_egl=/usr/share/glvnd/egl_vendor.d/10_nvidia.json
if [[ -z ${LIBGL_ALWAYS_SOFTWARE+x} && -c /dev/nvidia0 && -r "$nvidia_egl" ]]; then
    export LIBGL_ALWAYS_SOFTWARE=0
    export __EGL_VENDOR_LIBRARY_FILENAMES=${__EGL_VENDOR_LIBRARY_FILENAMES:-$nvidia_egl}
fi

export ROS_DOMAIN_ID=${GAZEBO_BENCHMARK_ROS_DOMAIN_ID:-74}
export GAZEBO_SITL_TESTS=1 GAZEBO_ADVANCED_CAMERA=1
export GAZEBO_ADVANCED_MISSION=simulation/missions/paradise_advanced_livraison_rapide.waypoints
export GAZEBO_ADVANCED_PARAMETERS=${GAZEBO_ADVANCED_PARAMETERS:-simulation/config/gazebo_advanced_livraison_rapide.parm}

reports=logs/paradise-advanced-chrono
mkdir -p -- "$reports"
report_dir=$(mktemp -d "$reports/livraison-rapide.XXXXXX")
printf 'Journaux et mesures dans %s\n' "$report_dir"
test_case='tests/vtol/integration/test_gazebo_takeoff.py::test_gazebo_advanced_lands_at_dlz_and_returns_to_runway[confirmed]'
traces=()
passed=0
status=0

for (( index=1; index<=repetitions; index++ )); do
    printf '\nVol %s sur %s\n' "$index" "$repetitions"
    run_dir="$report_dir/essai-$index"
    mkdir -- "$run_dir"
    label="Essai $index"
    if .venv/bin/python -m pytest -q --tb=short --show-capture=no -p no:cacheprovider \
        --basetemp="$run_dir/pytest" "$test_case" \
        2>&1 | tee "$run_dir/pytest.log"; then
        (( passed += 1 ))
    else
        label+=" (rejeté)"
        status=1
    fi
    trace="$run_dir/pytest/test_gazebo_advanced_lands_at_0/trace.json"
    if [[ -f "$trace" ]]; then
        traces+=("$label=$trace")
    fi
done

if (( ${#traces[@]} > 0 )); then
    .venv/bin/python simulation/analyze_advanced.py --skip-incomplete --output "$report_dir" "${traces[@]}"
fi
printf '\n%s sur %s vols ont satisfait les contrôles du banc. Journaux dans %s\n' \
    "$passed" "$repetitions" "$report_dir"
exit "$status"
