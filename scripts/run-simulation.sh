#!/usr/bin/env bash
set -e

scripts_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
foxglove=false
launch_args=()
for arg in "$@"; do
    case "$arg" in
        --foxglove) foxglove=true ;;
        -h|--help)
            echo "Использование: bash scripts/run-simulation.sh [--foxglove] [параметр:=значение ...]"
            exit 0
            ;;
        *) launch_args+=("$arg") ;;
    esac
done
set -- "${launch_args[@]}"

source "$scripts_dir/source-clover2.sh"
export FASTDDS_BUILTIN_TRANSPORTS="${FASTDDS_BUILTIN_TRANSPORTS:-UDPv4}"

world_args=(
    world:=nto_world
    world_name:=nto_world
    "bridge_config_file:=$scripts_dir/../config/nto_world_bridge.yaml"
)
for arg in "$@"; do
    if [[ "$arg" == world:=* && "$arg" != world:=nto_world ]]; then
        world_args=()
        break
    fi
done

if (( ${#world_args[@]} )); then
    project_dir="$(dirname -- "$scripts_dir")"
    gz_share="$(ros2 pkg prefix --share clover2_gz_sim)"
    if [[ ! "$gz_share/worlds/nto_world.sdf" -ef "$project_dir/worlds/nto_world.sdf" ]]; then
        echo "Мир ЛЭП не подключён к Clover2. Выполните bash scripts/setup_simulator.sh перед запуском." >&2
        exit 1
    fi
    export GZ_SIM_RESOURCE_PATH="$project_dir/models${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"

    params_file="$(ros2 pkg prefix --share clover2_sim)/params/klever5.yaml"
    launch_args=()
    for arg in "$@"; do
        if [[ "$arg" == params_file:=* ]]; then
            params_file="${arg#params_file:=}"
        else
            launch_args+=("$arg")
        fi
    done
    params_file="$(python3 - "$params_file" "$project_dir/config/nto_aruco.yaml" <<'PY'
from hashlib import sha256
from os import environ
from pathlib import Path
from sys import argv
from tempfile import NamedTemporaryFile

import yaml

class LaunchParamsDumper(yaml.SafeDumper):
    pass


def represent_string(dumper, value):
    # ROS launch processes backslash escapes before parsing the parameter YAML.
    style = "|" if "\n" in value else None
    return dumper.represent_scalar("tag:yaml.org,2002:str", value, style=style)


LaunchParamsDumper.add_representer(str, represent_string)
params = yaml.safe_load(Path(argv[1]).read_text())
params.setdefault("/map_server", {}).setdefault("ros__parameters", {})["map"] = argv[2]
contents = yaml.dump(params, Dumper=LaunchParamsDumper, sort_keys=False)
cache = Path(environ.get("XDG_CACHE_HOME") or Path.home() / ".cache") / "nto_lr"
cache.mkdir(parents=True, exist_ok=True)
target = cache / (sha256(contents.encode()).hexdigest() + ".yaml")
if not target.exists():
    with NamedTemporaryFile(mode="w", dir=cache, delete=False) as temp:
        temp.write(contents)
    Path(temp.name).replace(target)
print(target)
PY
)"
    set -- "params_file:=$params_file" "${launch_args[@]}"
fi

if "$foxglove" && ! bash "$scripts_dir/start-foxglove-bridge.sh"; then
    echo "Gazebo запускается без Foxglove Bridge." >&2
fi
exec ros2 launch clover2_sim gz_simple.launch.py enable_front_camera:=true "${world_args[@]}" "$@"
