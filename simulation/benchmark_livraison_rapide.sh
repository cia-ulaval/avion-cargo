#!/usr/bin/env bash
set -Eeuo pipefail

# Keep the original unattended invocation and its optional parameter overlay.
if (( $# == 0 )) || [[ "$1" =~ ^[0-9]+$ ]]; then
    runs=${1:-3}
    if (( $# )); then
        shift
    fi
    set -- livraison-rapide --runs "$runs" "$@"
    if [[ -n ${GAZEBO_ADVANCED_PARAMETERS:-} ]]; then
        set -- "$@" --parameters "$GAZEBO_ADVANCED_PARAMETERS"
    fi
fi
exec bash "$(dirname -- "${BASH_SOURCE[0]}")/benchmark_gazebo_missions.sh" "$@"
