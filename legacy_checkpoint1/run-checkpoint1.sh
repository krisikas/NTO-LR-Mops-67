#!/usr/bin/env bash
set -eo pipefail

scripts_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$scripts_dir/source-clover2.sh"
set -u

project_dir="$(dirname -- "$scripts_dir")"
bag="${1:-$project_dir/bags/checkpoint1_$(date +%Y%m%d_%H%M%S)}"
mkdir -p "$(dirname -- "$bag")"
if [[ -e "$bag" ]]; then
    echo "Путь записи уже существует: $bag" >&2
    exit 1
fi

export FASTDDS_BUILTIN_TRANSPORTS="${FASTDDS_BUILTIN_TRANSPORTS:-UDPv4}"
inspector_pid=
bag_pid=
cleanup() {
    if [[ -n "$bag_pid" ]]; then
        kill -TERM "$bag_pid" 2>/dev/null || true
        wait "$bag_pid" || true
    fi
    if [[ -n "$inspector_pid" ]]; then
        kill -TERM "$inspector_pid" 2>/dev/null || true
        wait "$inspector_pid" || true
    fi
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

ros2 bag record --storage mcap --storage-preset-profile zstd_fast --output "$bag" --topics \
    /clock /tf /tf_static /aruco_tracker/pose /mavros/local_position/pose \
    /mavros/extended_state /fcu_bridge/state /rosout \
    /front_camera/camera/image_raw /front_camera/camera/camera_info \
    /main_camera/camera/image_raw /main_camera/camera/camera_info \
    /main_camera/cam_feature/output/markers /main_camera/cam_feature/output/aruco/debug \
    /nto/checkpoint1/view /nto/checkpoint1/phase /nto/checkpoint1/route /insulators \
    /nto/checkpoint1/debug/overlay /nto/checkpoint1/debug/masks \
    /nto/checkpoint1/debug/scene /nto/checkpoint1/debug/status /nto/checkpoint1/debug/metrics \
    > "$bag.log" 2>&1 &
bag_pid=$!

for ((attempt=0; attempt<40; attempt++)); do
    if grep -q 'Recording\.\.\.' "$bag.log"; then
        break
    fi
    if ! kill -0 "$bag_pid" 2>/dev/null; then
        cat "$bag.log" >&2
        exit 1
    fi
    sleep 0.25
done
if ! grep -q 'Recording\.\.\.' "$bag.log"; then
    echo "Запись rosbag не готова: $bag.log" >&2
    exit 1
fi

python3 "$scripts_dir/inspect_checkpoint1.py" &
inspector_pid=$!
echo "Запись полёта: $bag"
python3 "$scripts_dir/fly_checkpoint1.py"
