#!/usr/bin/env bash
set -e

bridge_ready() {
    local headers
    headers=$(curl --noproxy '*' --silent --max-time 0.5 \
        --dump-header - --output /dev/null \
        --header 'Connection: Upgrade' \
        --header 'Upgrade: websocket' \
        --header 'Sec-WebSocket-Version: 13' \
        --header 'Sec-WebSocket-Key: dGhlIHNhbXBsZSBub25jZQ==' \
        --header 'Sec-WebSocket-Protocol: foxglove.sdk.v1, foxglove.websocket.v1' \
        http://127.0.0.1:8765/ || true)
    [[ "$headers" == 'HTTP/1.1 101 '* ]] &&
        grep -Eiq '^sec-websocket-protocol: foxglove\.(sdk|websocket)\.v1[[:space:]]*$' <<< "$headers"
}

if bridge_ready; then
    exit 0
fi

source /opt/ros/jazzy/setup.bash

if ! ros2 pkg prefix foxglove_bridge >/dev/null 2>&1; then
    sudo apt-get update
    sudo apt-get install -y --no-install-recommends ros-jazzy-foxglove-bridge
fi

state_dir="${XDG_STATE_HOME:-$HOME/.local/state}/clover2"
mkdir -p "$state_dir"
log_file="$state_dir/foxglove-bridge.log"

# Keep one bridge when launch commands overlap.
nohup flock --nonblock --no-fork "$state_dir/foxglove-bridge.lock" \
    ros2 launch foxglove_bridge foxglove_bridge_launch.xml address:=127.0.0.1 port:=8765 \
    </dev/null >>"$log_file" 2>&1 &

deadline=$((SECONDS + 15))
until bridge_ready; do
    if (( SECONDS >= deadline )); then
        echo "Foxglove Bridge did not become ready at ws://127.0.0.1:8765. See $log_file" >&2
        exit 1
    fi
    sleep 0.25
done
