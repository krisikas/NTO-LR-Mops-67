#!/usr/bin/env bash
set -e

scripts_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$scripts_dir/source-clover2.sh"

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
    install -m 644 "$scripts_dir/../worlds/nto_world.sdf" "$gz_share/worlds/nto_world.sdf"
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

params = yaml.safe_load(Path(argv[1]).read_text())
params.setdefault("/map_server", {}).setdefault("ros__parameters", {})["map"] = argv[2]
contents = yaml.safe_dump(params, sort_keys=False)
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

bash "$scripts_dir/start-foxglove-bridge.sh"
exec ros2 launch clover2_sim gz_simple.launch.py enable_front_camera:=true "${world_args[@]}" "$@"
