#!/usr/bin/env bash
set -eo pipefail

scripts_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
project_dir="$(dirname -- "$scripts_dir")"

source "$scripts_dir/source-clover2.sh"
set -u

ws_dir="${NTO_WS_DIR:-$HOME/.nto_ws}"

mkdir -p "$ws_dir"
echo "Сборка ROS 2 пакетов из $project_dir/src в $ws_dir..."
colcon --log-base "$ws_dir/log" build \
    --base-paths "$project_dir/src" \
    --build-base "$ws_dir/build" \
    --install-base "$ws_dir/install" \
    "$@"
echo "Сборка завершена. Окружение: source $ws_dir/install/setup.bash"
