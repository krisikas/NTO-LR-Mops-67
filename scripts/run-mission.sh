#!/usr/bin/env bash
set -eo pipefail

scripts_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
project_dir="$(dirname -- "$scripts_dir")"

source "$scripts_dir/source-clover2.sh"
set -u
export FASTDDS_BUILTIN_TRANSPORTS="${FASTDDS_BUILTIN_TRANSPORTS:-UDPv4}"

ws_dir="${NTO_WS_DIR:-$HOME/.nto_ws}"
src_hash="$(find "$project_dir/src" -type f ! -path '*/__pycache__/*' | sort | xargs sha256sum | sha256sum | awk '{print $1}')"
prev_hash="$(cat "$ws_dir/.src_hash" 2>/dev/null || true)"

if [[ ! -r "$ws_dir/install/setup.bash" ]] || [[ "$src_hash" != "$prev_hash" ]]; then
    echo "Обнаружены изменения в src/, выполняю colcon build в $ws_dir..."
    bash "$scripts_dir/build_workspace.sh"
    printf '%s\n' "$src_hash" > "$ws_dir/.src_hash"
fi

set +u
source "$ws_dir/install/setup.bash"
set -u

mkdir -p "$ws_dir/debug_runs" "$ws_dir/bags"
echo "Запуск единой миссии NTO (веб-панель: http://127.0.0.1:8080/)"
exec ros2 launch nto_powerline_bringup mission.launch.py \
    "project_dir:=$project_dir" \
    "work_dir:=$ws_dir" \
    "$@"
