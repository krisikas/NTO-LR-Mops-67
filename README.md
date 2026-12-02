# NTO LR

Код обследования ЛЭП для задачи [«Почти как на финале»](task.md).

## С чего начать

- [Передача проекта и запуск на macOS через Linux-VM](docs/HANDOFF.md)
- [Карта кода, моделей и ROS-топиков](docs/ARCHITECTURE.md)
- [Первый чекпоинт, критерии и Foxglove](docs/checkpoint-1.md)
- [Условие полной задачи](task.md) и [инструкции для агента](AGENTS.md)

## Среда и запуск

Используется штатный Dev Container Clover2. В нём `/home/dev/clover2-dev` содержит рабочее пространство симулятора, а `/home/dev/nto_lr` — код НТО.

1. На Ubuntu установите Docker с Compose и расширение Dev Containers для VS Code. Если Clover2 ещё не установлен, клонируйте его отдельно.

   ```bash
   git clone https://github.com/klever-coex/clover2-dev.git ~/clover2-dev
   ```

2. В `~/clover2-dev/docker/devcontainer/common.compose.yaml` добавьте одну строку в список `volumes` сервиса `clover2-dev-devel`, если её ещё нет:

   ```yaml
   - "${NTO_PROJECT_DIR:-${HOME}/Desktop/НТО_ЛР}:/home/dev/nto_lr"
   ```

   По умолчанию это папка `~/Desktop/НТО_ЛР`. Для другого пути задайте `NTO_PROJECT_DIR` в окружении, из которого запускается VS Code.

3. Откройте **clover2-dev** в VS Code и выберите **Dev Containers: Reopen in Container** со штатным профилем Clover2. Если контейнер уже был создан до добавления монтирования, один раз выполните **Dev Containers: Rebuild Container**, чтобы Docker пересоздал его с новым путём.

4. Если Clover2 ещё не собран, выполните в терминале контейнера:

   ```bash
   cd /home/dev/clover2-dev
   vcs import src --recursive < repos/simulation_stable.yaml
   source /opt/ros/jazzy/setup.bash
   colcon build --symlink-install
   ```

5. Запустите симулятор из терминала того же контейнера:

   ```bash
   bash /home/dev/nto_lr/scripts/run-simulation.sh
   ```

   Скрипт копирует [NTO World](worlds/nto_world.sdf) в каталог миров установленного пакета `clover2_gz_sim` и запускает Gazebo с нижней и фронтальной камерами. Для запуска штатного мира передайте `world:=clover2_aruco`.

   Скрипт также поднимает Foxglove Bridge. Если пакета моста ещё нет, скрипт установит его через `sudo apt-get` внутри контейнера. Подключите клиент Foxglove к `ws://127.0.0.1:8765`.

В NTO World поле ArUco занимает 13,6 × 13,6 м. В сетке 14 × 14 маркеров со стороной 0,36 м и шагом 1 м. Маркеры 0–48 сохраняют координаты и ориентацию предыдущей карты. Текстура и [карта для Clover2](config/nto_aruco.yaml) пересоздаются командой `python3 /home/dev/nto_lr/scripts/expand_aruco_map.py` после подключения окружения ROS 2 и Clover2.

## Опора ЛЭП

[Модель опоры](models/nto_tower/model.sdf) включена в NTO World как `tower_01` в центре поля с поворотом 25°. Локальное начало координат модели находится в центре основания, лицевая сторона обращена вдоль `−Y`, а траверсы идут вдоль `X`. При взгляде на синюю табличку изоляторы нумеруются от верхнего правого против часовой стрелки. Цвета позиций 1–4 заданы в порядке чёрный, коричневый, красный, чёрный.

Модель пересоздаётся командой `python3 /home/dev/nto_lr/scripts/generate_tower.py`. Функция `build_tower(colors)` принимает отдельный цвет для каждой позиции. Точки крепления проводов заданы фреймами `wire_attachment_1`–`wire_attachment_4`.

## Полёт первого чекпоинта

В первом терминале Dev Container запустите NTO World:

```bash
FASTDDS_BUILTIN_TRANSPORTS=UDPv4 bash /home/dev/nto_lr/scripts/run-simulation.sh
```

Дождитесь `Ready for takeoff!` и загрузки 196 маркеров. Во втором терминале запустите обследование:

```bash
bash /home/dev/nto_lr/scripts/run-checkpoint1.sh
```

Скрипт стартует узел распознавания, выполняет один полёт и сохраняет MCAP в `bags/checkpoint1_*`. По завершении в терминале появляются результат и подтверждение посадки. Если rosbag2 отсутствует в контейнере, установите `ros-jazzy-ros2bag` и `ros-jazzy-rosbag2-storage-mcap`. Описание сообщения и команды повторной обработки приведены в [документации чекпоинта](docs/checkpoint-1.md).

Для просмотра полёта и распознавания подключите Foxglove к `ws://127.0.0.1:8765` и импортируйте [раскладку первого чекпоинта](foxglove/checkpoint1.json) через **Layouts → Import from file…**. Те же панели работают с новым MCAP, который записывает `run-checkpoint1.sh`.
