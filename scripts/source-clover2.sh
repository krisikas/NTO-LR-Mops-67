#!/usr/bin/env bash
# Source this file in Bash before launching the project.

if [[ ! -r /opt/ros/jazzy/setup.bash ]]; then
    echo 'ROS 2 Jazzy не найден в /opt/ros/jazzy. См. docs/HANDOFF.md.' >&2
    return 1
fi

if [[ -z "${CLOVER2_WORKSPACE:-}" ]]; then
    if [[ -r /home/dev/clover2-dev/install/setup.bash ]]; then
        CLOVER2_WORKSPACE=/home/dev/clover2-dev
    else
        CLOVER2_WORKSPACE="$HOME/clover2-dev"
    fi
fi
if [[ ! -r "$CLOVER2_WORKSPACE/install/setup.bash" ]]; then
    echo "Сборка Clover2 не найдена в $CLOVER2_WORKSPACE/install. Задайте CLOVER2_WORKSPACE. См. docs/HANDOFF.md." >&2
    return 1
fi

source /opt/ros/jazzy/setup.bash
source "$CLOVER2_WORKSPACE/install/setup.bash"
