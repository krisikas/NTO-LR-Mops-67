# Передача NTO LR

Текущая версия воспроизводит первый чекпоинт: обследование одной опоры в NTO World, распознавание четырёх изоляторов и возврат к месту взлёта.

## Открыть проект

1. Распакуйте архив исходников и откройте папку `nto_lr` в IDE. Начните с [README](../README.md), [условия](../task.md) и [карты проекта](ARCHITECTURE.md). Для работы с кодовым агентом укажите корень проекта, где лежит [AGENTS.md](../AGENTS.md).
2. Для просмотра полётов распакуйте архив записей **в ту же родительскую папку**. Внутри `nto_lr` появится каталог `bags/`.
3. Для просмотра на macOS откройте в Foxglove файл `bags/checkpoint1_foxglove/checkpoint1_foxglove_0.mcap` и импортируйте [раскладку](../foxglove/checkpoint1.json). Камеры, CV-маски, TF, траектория и результат уже записаны в MCAP. Этот шаг работает без ROS и симулятора.

## Запустить в виртуальной машине

- **Apple Silicon**. Для готового окружения Clover2 используйте UTM и образ ARM64. [Инструкция Clover2 для UTM](https://clover2.klever-doc.tech/ru/Simulator/Installation/UTM.html)
- **Intel Mac**. Используйте Ubuntu 24.04 x86_64 в виртуальной машине и либо соберите Clover2 в гостевой Ubuntu, либо воспользуйтесь [инструкцией для Dev Container](../README.md#среда-и-запуск). Выбор штатного образа зависит от гипервизора. [Варианты установки Clover2](https://clover2.klever-doc.tech/ru/Simulator/Installation.html)

Распакуйте проект на диске гостевой Ubuntu, например в `~/nto_lr`. В готовом образе Clover2 рабочее пространство обычно находится в `~/clover2-dev`. Если готовый образ содержит другие версии, сверяйтесь с проверенными ревизиями ниже. Папки `build/` и `install/` создаются на той машине и по тому пути, где будет запускаться Clover2. В частности, симлинки сборки Dev Container указывают на пути внутри контейнера. [Запуск Clover2 в готовой VM](https://clover2.klever-doc.tech/ru/Simulator/Usage.html)

| Компонент | Версия в контрольной среде |
| --- | --- |
| Ubuntu, ROS, Gazebo | Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic |
| `clover2-dev` | `2854ac9a231da4d155a564949fdffb618f138ed0` |
| `clover2` | `v0.2.0-rc.10` / `2b58f2dd848b8b7ad470d0f9820b8bdffcd38380` |
| `clover2-sim` | `1bd410197834548f0f743dcbcb5dc6aa73fc3d5c` |
| PX4 SITL | `v1.16.1` / `94cb2012792b2ae89f0b147cfee53ee31ae550be` |

Если нужна сборка с нуля, подготовьте отдельную папку Clover2 и зафиксируйте проверенную ревизию.

```bash
git clone https://github.com/klever-coex/clover2-dev.git ~/clover2-dev
git -C ~/clover2-dev checkout --detach 2854ac9a231da4d155a564949fdffb618f138ed0
```

Дальше выполните импорт через `repos/simulation_stable.yaml` и сборку по шагам из [README](../README.md#среда-и-запуск). Для варианта с Dev Container задайте `NTO_PROJECT_DIR="$HOME/nto_lr"` при открытии VS Code. Для сборки в госте подготовьте ROS 2 Jazzy, Gazebo Harmonic и зависимости рабочих пакетов. [Требования clover2-sim](https://github.com/klever-coex/clover2-sim/blob/1bd410197834548f0f743dcbcb5dc6aa73fc3d5c/README.md)

Укажите путь до собранного Clover2 в каждом терминале, если он отличается от `~/clover2-dev` или штатного `/home/dev/clover2-dev`.

```bash
export CLOVER2_WORKSPACE="$HOME/clover2-dev"
cd ~/nto_lr
source scripts/source-clover2.sh
ros2 pkg prefix --share clover2_gz_sim
ros2 pkg prefix --share clover2_sim
```

Пакет `clover2_gz_sim` должен быть доступен для записи текущему пользователю. При старте скрипт кладёт туда копию NTO World. Для записи и повторного распознавания нужен rosbag2 с MCAP. Если этих пакетов или Foxglove Bridge ещё нет, установите их в среду запуска ROS.

```bash
sudo apt-get install ros-jazzy-ros2bag ros-jazzy-rosbag2-storage-mcap ros-jazzy-foxglove-bridge
```

### Контрольный полёт

1. В первом терминале из корня проекта выполните `FASTDDS_BUILTIN_TRANSPORTS=UDPv4 bash scripts/run-simulation.sh`.
2. Дождитесь `Ready for takeoff!` и проверьте, что узлы ArUco загрузили 196 маркеров. Убедитесь, что обе камеры публикуют кадры, а нижняя видит текстуру с метками. NTO World задаёт Ogre2 и использует PBR-текстуру поля. Готовые UTM-образы Clover2 используют Ogre1 по умолчанию, поэтому проверьте отрисовку до запуска полёта. [Рендереры в Clover2](https://clover2.klever-doc.tech/ru/Simulator/Usage.html#render-engine)
3. Во втором терминале из корня проекта выполните `bash scripts/run-checkpoint1.sh`. Скрипт запишет новый MCAP в `bags/`. Ожидаемые координаты, цвета и диагностика заданы в [чекпоинте 1](checkpoint-1.md).
4. Для живых данных используйте `ws://127.0.0.1:8765` из среды, где запущен Foxglove Bridge. Если Foxglove работает на Mac, а мост запущен в Linux-госте, при настроенном SSH выполните на Mac `ssh -N -L 8765:127.0.0.1:8765 USER@VM_IP` и подключитесь к тому же WebSocket. Если ROS запущен в Dev Container внутри гостя, порт моста должен быть доступен на гостевой стороне туннеля.

### Повторное распознавание

Выполните команды из корня проекта. Для повторной обработки достаточно ROS 2 Jazzy с `rosbag2_py`, MCAP, `cv_bridge`, OpenCV и NumPy.

```bash
source /opt/ros/jazzy/setup.bash
python3 scripts/replay_checkpoint1.py bags/checkpoint1_verified_final
```

В контрольной записи центр основания находится рядом с `(6.60, 6.60)` м. Ожидаемые цвета позиций 1–4 — `black`, `brown`, `red`, `black`. В отчёте должны присутствовать три ракурса и `"rear_confirmed": true`.

## Записи полётов

| Каталог в `bags/` | Назначение |
| --- | --- |
| `checkpoint1_verified_final` | Контрольная запись для повторного вычисления результата и проверки посадки. |
| `checkpoint1_foxglove` | Рекомендуемая запись для просмотра камер, масок, 3D-сцены и численных метрик. |
| `checkpoint1_20261125_191926` | Дополнительная запись чекпоинта. |
| `checkpoint1_20261125_191851` | Короткая запись запуска, около 3,6 с. |
| `navigation_20261125_180851` | Диагностика навигации, камеры и TF. |

Храните проект в общем Git-репозитории команды, а архив MCAP — в общем файловом хранилище с контрольной суммой. В передачу входят готовый SDF, OBJ-меши и текстура карты, а также скрипты их генерации.
