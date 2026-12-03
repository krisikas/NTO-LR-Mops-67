#!/usr/bin/env bash
set -eo pipefail

scripts_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$scripts_dir/source-clover2.sh"
set -u
export FASTDDS_BUILTIN_TRANSPORTS="${FASTDDS_BUILTIN_TRANSPORTS:-UDPv4}"

mission="${1:-takeoff}"
case "$mission" in
    takeoff)
        exec python3 "$scripts_dir/base_tests/takeoff.py"
        ;;
    square)
        exec python3 "$scripts_dir/base_tests/square.py"
        ;;
    camera)
        shift || true
        exec python3 "$scripts_dir/check_camera.py" "$@"
        ;;
    *)
        echo "Использование: $0 [takeoff|square|camera]" >&2
        exit 1
        ;;
esac
