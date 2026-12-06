#!/usr/bin/env bash
set -eo pipefail

scripts_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
simulation_args=()
mission_args=()

for arg in "$@"; do
    case "$arg" in
        --foxglove) simulation_args+=(--foxglove) ;;
        -h|--help)
            echo "Использование: bash scripts/run-all.sh [--foxglove] [параметр_миссии:=значение ...]"
            exit 0
            ;;
        ?*:=*) mission_args+=("$arg") ;;
        *)
            echo "Неизвестный аргумент: $arg. См. bash scripts/run-all.sh --help." >&2
            exit 2
            ;;
    esac
done

simulation_pid=
mission_pid=
cleanup() {
    local pid
    for pid in "$simulation_pid" "$mission_pid"; do
        if [[ -n "$pid" ]]; then
            kill -TERM -- "-$pid" 2>/dev/null || true
        fi
    done
    wait || true
}

trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

# Give each launcher its own process group so cleanup also reaches a build in progress.
set -m
bash "$scripts_dir/run-simulation.sh" "${simulation_args[@]}" &
simulation_pid=$!
bash "$scripts_dir/run-mission.sh" "${mission_args[@]}" &
mission_pid=$!

while kill -0 "$simulation_pid" 2>/dev/null && kill -0 "$mission_pid" 2>/dev/null; do
    sleep 0.25
done

if kill -0 "$simulation_pid" 2>/dev/null; then
    wait "$mission_pid"
else
    wait "$simulation_pid"
fi
