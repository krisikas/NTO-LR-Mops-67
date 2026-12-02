# Настройка среды и запуск в VM / Dev Container

Среда разработки — **Ubuntu 24.04**, **ROS 2 Jazzy**, **Gazebo Harmonic** и **Clover2**. На macOS симулятор запускается внутри Linux VM (UTM для Apple Silicon или VMware/VirtualBox для Intel) либо в Dev Container.

## Проверенные версии Clover2

| Компонент | Версия |
| --- | --- |
| Ubuntu, ROS, Gazebo | Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic |
| `clover2-dev` | `2854ac9a231da4d155a564949fdffb618f138ed0` |
| `clover2` | `v0.2.0-rc.10` / `2b58f2dd848b8b7ad470d0f9820b8bdffcd38380` |
| `clover2-sim` | `1bd410197834548f0f743dcbcb5dc6aa73fc3d5c` |
| PX4 SITL | `v1.16.1` / `94cb2012792b2ae89f0b147cfee53ee31ae550be` |

## Установка Clover2 (если собирается с нуля)

```bash
git clone https://github.com/klever-coex/clover2-dev.git ~/clover2-dev
git -C ~/clover2-dev checkout --detach 2854ac9a231da4d155a564949fdffb618f138ed0
cd ~/clover2-dev
vcs import src --recursive < repos/simulation_stable.yaml
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
```

Дополнительные пакеты ROS 2 для записи MCAP и визуализации в Foxglove:

```bash
sudo apt-get install -y ros-jazzy-ros2bag ros-jazzy-rosbag2-storage-mcap ros-jazzy-foxglove-bridge
```

## Подключение рабочего пространства Clover2

Скрипты проекта ищут Clover2 в `/home/dev/clover2-dev` или `~/clover2-dev`. Если путь отличается, задайте переменную:

```bash
export CLOVER2_WORKSPACE="$HOME/clover2-dev"
```

Пакет `clover2_gz_sim` должен быть доступен для записи текущему пользователю, так как `scripts/run-simulation.sh` копирует туда `worlds/nto_world.sdf`.

## Запуск и визуализация

1. Настройка (один раз или после изменения карты/модели):
   ```bash
   bash scripts/setup_simulator.sh
   ```
2. Генерация случайного мира ЛЭП:
   ```bash
   python3 scripts/generate_world.py
   ```
3. Запуск симулятора:
   ```bash
   bash scripts/run-simulation.sh
   ```
   > Примечание: `nto_world.sdf` использует рендерер `ogre2` для корректной отрисовки PBR-текстуры поля ArUco.
4. Запуск тестовой миссии во втором терминале:
   ```bash
   bash scripts/run-test-mission.sh takeoff
   ```
5. Подключение Foxglove: `ws://127.0.0.1:8765` (при запуске на Mac через VM пробросьте порт: `ssh -N -L 8765:127.0.0.1:8765 USER@VM_IP`).
