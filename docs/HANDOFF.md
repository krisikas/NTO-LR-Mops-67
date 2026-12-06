# Среда разработки и проверка стенда

Пошаговое развёртывание проекта описано в [README](../README.md). Для тестов команда использовала готовый образ UTM `simulator-arm64-0.1.0-dev.0+ffd69c2.qcow2`. Образ загружается с [официальной страницы симулятора](https://klever-doc.tech/ru/p/simulator).

## Версии для сборки Clover2 из исходников

| Компонент | Версия |
| --- | --- |
| Ubuntu, ROS, Gazebo | Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic |
| `clover2-dev` | `2854ac9a231da4d155a564949fdffb618f138ed0` |
| `clover2` | `v0.2.0-rc.10` / `2b58f2dd848b8b7ad470d0f9820b8bdffcd38380` |
| `clover2-sim` | `1bd410197834548f0f743dcbcb5dc6aa73fc3d5c` |
| PX4 SITL | `v1.16.1` / `94cb2012792b2ae89f0b147cfee53ee31ae550be` |

Готовому образу VMware или UTM дополнительная сборка Clover2 не требуется. Для сборки с нуля сначала подготовьте зависимости по инструкции Clover2. [Настройка Dev Container](https://clover2.klever-doc.tech/ru/Simulator/Installation/DevContainer.html)

```bash
git clone https://github.com/klever-coex/clover2-dev.git ~/clover2-dev
git -C ~/clover2-dev checkout --detach 2854ac9a231da4d155a564949fdffb618f138ed0
cd ~/clover2-dev
vcs import src --recursive < repos/simulation_stable.yaml
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
```

## Пути и конфигурация проекта

Если Clover2 установлен за пределами `/home/dev/clover2-dev` и `~/clover2-dev`, укажите его рабочий каталог в каждом терминале.

```bash
export CLOVER2_WORKSPACE=/путь/к/clover2-dev
```

При выполнении `scripts/setup_simulator.sh` каталог `worlds` установленного пакета `clover2_gz_sim` должен быть доступен для записи текущему пользователю. Скрипт создаёт в нём ссылку на мир проекта. `run-simulation.sh` использует эту ссылку и передаёт актуальную карту ArUco в параметры запуска. Мир `nto_world.sdf` использует Ogre2 для отрисовки текстуры ArUco.

## Проверка камер и TF

Выполните из корня проекта после запуска Gazebo.

```bash
bash scripts/run-test-mission.sh camera main_camera
bash scripts/run-test-mission.sh camera front_camera
source scripts/source-clover2.sh
ros2 topic echo /main_camera/camera/camera_info --once
ros2 topic echo /front_camera/camera/camera_info --once
ros2 run tf2_ros tf2_echo base_link front_camera_link
```

Команда проверки камеры печатает фактический `frame_id`. Для проверки TF нижней камеры повторите `tf2_echo` с этим `frame_id`. Для отдельной проверки взлёта или полёта по квадрату используйте `bash scripts/run-test-mission.sh takeoff` или `bash scripts/run-test-mission.sh square`, когда миссия обследования не выполняется.

## Запись и визуализация

Установите пакеты для тех функций, которые собираетесь использовать.

```bash
# Запись MCAP
sudo apt-get install -y ros-jazzy-ros2bag ros-jazzy-rosbag2-storage-mcap

# Опциональный мост Foxglove
sudo apt-get install -y ros-jazzy-foxglove-bridge
```

С параметром `record_bag:=true` запись сохраняется в `~/.nto_ws/bags/mission_*`. Диагностика миссии сохраняется в `~/.nto_ws/debug_runs/`. При заданном `NTO_WS_DIR` эти каталоги находятся внутри него.

Флаг `--foxglove` запускает отдельный фоновый мост или использует уже работающий на порту 8765. Для доступа к панели и Foxglove с хоста можно пробросить порты через SSH, если приём SSH-соединений настроен в гостевой Linux.

```bash
ssh -N -L 8080:127.0.0.1:8080 -L 8765:127.0.0.1:8765 USER@VM_IP
```

После проброса на хосте доступны [веб-панель](http://127.0.0.1:8080/) и адрес Foxglove `ws://127.0.0.1:8765`, если мост был запущен. Для Dev Container пробросьте эти порты в редакторе.
