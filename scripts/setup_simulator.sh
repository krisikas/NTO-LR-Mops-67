#!/usr/bin/env bash
set -eo pipefail

scripts_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
project_dir="$(dirname -- "$scripts_dir")"

source "$scripts_dir/source-clover2.sh"
set -u

echo "[1/4] Проверка пакетов Clover2..."
gz_share="$(ros2 pkg prefix --share clover2_gz_sim)"
ros2 pkg prefix --share clover2_sim >/dev/null
ros2 pkg prefix --share clover2_map >/dev/null
if [[ ! -w "$gz_share/worlds" ]]; then
    echo "Каталог $gz_share/worlds недоступен для записи. Используйте сборку Clover2 из своего рабочего пространства." >&2
    exit 1
fi

echo "[2/4] Расширение карты ArUco (196 маркеров, 13.6 x 13.6 м)..."
python3 "$scripts_dir/expand_aruco_map.py"

echo "[3/4] Генерация базовых моделей опоры и мешей..."
python3 "$scripts_dir/generate_tower.py"

echo "[4/4] Подключение мира ЛЭП к Clover2..."
ln -sfn -- "$project_dir/worlds/nto_world.sdf" "$gz_share/worlds/nto_world.sdf"

echo "Настройка симулятора завершена."
echo "Для генерации случайного мира ЛЭП выполните: python3 $scripts_dir/generate_world.py"
echo "Для запуска симулятора выполните: bash $scripts_dir/run-simulation.sh"
