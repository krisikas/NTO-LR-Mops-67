#!/usr/bin/env bash
set -eo pipefail

scripts_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
project_dir="$(dirname -- "$scripts_dir")"

source "$scripts_dir/source-clover2.sh"
set -u

echo "[1/4] Проверка пакетов Clover2 и ROS 2..."
ros2 pkg prefix --share clover2_gz_sim >/dev/null
ros2 pkg prefix --share clover2_sim >/dev/null

if ! ros2 pkg prefix foxglove_bridge >/dev/null 2>&1; then
    echo "Внимание: пакет foxglove_bridge не найден. Для визуализации установите: sudo apt-get install -y ros-jazzy-foxglove-bridge" >&2
fi

if ! ros2 bag --help >/dev/null 2>&1; then
    echo "Внимание: ros2 bag не найден. Для записи MCAP установите: sudo apt-get install -y ros-jazzy-ros2bag ros-jazzy-rosbag2-storage-mcap" >&2
fi

echo "[2/4] Расширение карты ArUco (196 маркеров, 13.6 x 13.6 м)..."
python3 "$scripts_dir/expand_aruco_map.py"

echo "[3/4] Генерация базовых моделей опоры и мешей..."
python3 "$scripts_dir/generate_tower.py"

echo "[4/4] Выставление прав на запуск скриптов..."
chmod +x "$scripts_dir"/*.sh

echo "Настройка симулятора завершена."
echo "Для генерации случайного мира ЛЭП выполните: python3 $scripts_dir/generate_world.py"
echo "Для запуска симулятора выполните: bash $scripts_dir/run-simulation.sh"
