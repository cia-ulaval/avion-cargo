#!/usr/bin/env bash
# Run a command, then set the listed BCM GPIO pins to output LOW.
# Usage: ./run_with_gpio_cleanup.sh GPIO [GPIO ...] -- COMMAND [ARG ...]

set -u

pins=()
while (($#)) && [[ "$1" != "--" ]]; do
    if [[ ! "$1" =~ ^[0-9]+$ ]]; then
        echo "Invalid GPIO number: $1" >&2
        exit 2
    fi
    pins+=("$1")
    shift
done

if (($# == 0)); then
    echo "Usage: $0 GPIO [GPIO ...] -- COMMAND [ARG ...]" >&2
    exit 2
fi
shift # --

if ((${#pins[@]} == 0)) || (($# == 0)); then
    echo "Usage: $0 GPIO [GPIO ...] -- COMMAND [ARG ...]" >&2
    exit 2
fi

command -v pinctrl >/dev/null || {
    echo "Error: pinctrl is required" >&2
    exit 127
}
command -v setsid >/dev/null || {
    echo "Error: setsid is required" >&2
    exit 127
}

child_pid=""

cleanup() {
    local status=$?
    local cleanup_failed=0
    trap - EXIT INT TERM HUP

    for pin in "${pins[@]}"; do
        echo "Setting GPIO $pin LOW" >&2
        pinctrl set "$pin" op dl || cleanup_failed=1
    done

    if ((status == 0 && cleanup_failed != 0)); then
        status=1
    fi
    exit "$status"
}

forward_signal() {
    local signal_name=$1
    local fallback_status=$2

    if [[ -n "$child_pid" ]]; then
        kill -s "$signal_name" -- "-$child_pid" 2>/dev/null || true
        wait "$child_pid"
        local status=$?
        child_pid=""
        exit "$status"
    fi
    exit "$fallback_status"
}

trap cleanup EXIT
trap 'forward_signal INT 130' INT
trap 'forward_signal TERM 143' TERM
trap 'forward_signal HUP 129' HUP

# Run the command in its own process group so signals can be forwarded to it.
setsid -- "$@" &
child_pid=$!
wait "$child_pid"
status=$?
child_pid=""
exit "$status"
