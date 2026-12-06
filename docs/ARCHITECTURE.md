# Карта проекта

[Условие и баллы](../task.md) · [Окружение и VM](HANDOFF.md) · [Спецификация чекпоинта 1](checkpoint-1.md)

## Структура каталогов

| Файл или каталог | Роль |
| --- | --- |
| [`scripts/setup_simulator.sh`](../scripts/setup_simulator.sh) | Проверка пакетов Clover2, расширение карты ArUco, сборка моделей и подключение мира ЛЭП к Clover2. |
| [`scripts/source-clover2.sh`](../scripts/source-clover2.sh) | Подключение окружения ROS 2 Jazzy и рабочего пространства Clover2. |
| [`scripts/expand_aruco_map.py`](../scripts/expand_aruco_map.py) | Генерация текстуры [`models/nto_aruco/aruco_grid.png`](../models/nto_aruco/aruco_grid.png) и карты [`config/nto_aruco.yaml`](../config/nto_aruco.yaml) на 196 маркеров (14 × 14). |
| [`scripts/generate_tower.py`](../scripts/generate_tower.py) | Генератор модели опоры `nto_tower`, мешей (`ceramic.obj`, `eye.obj`, `bolt.obj`, `plate_face.obj`) и фреймов `wire_attachment_1`–`wire_attachment_4`. |
| [`scripts/generate_world.py`](../scripts/generate_world.py) | Генератор случайного мира ЛЭП (3 опоры, 12 изоляторов, 8 проводов) в [`worlds/nto_world.sdf`](../worlds/nto_world.sdf) и эталона в `config/world_ground_truth.json`. |
| [`scripts/run-simulation.sh`](../scripts/run-simulation.sh) | Запуск Gazebo с миром `nto_world`, двумя камерами и мостом [`config/nto_world_bridge.yaml`](../config/nto_world_bridge.yaml). Foxglove включается флагом `--foxglove`. |
| [`scripts/run-mission.sh`](../scripts/run-mission.sh) | Сборка при необходимости и запуск единого `mission.launch.py` из `nto_powerline_bringup`. |
| [`scripts/run-all.sh`](../scripts/run-all.sh) | Запуск симулятора и нод миссии из одного терминала. |
| [`scripts/build_workspace.sh`](../scripts/build_workspace.sh) | Сборка ROS 2 пакетов из `src/` через `colcon build`. |
| [`src/nto_powerline_vision/`](../src/nto_powerline_vision/) | ROS 2 пакет CV: детекция 3 опор, классификация изоляторов, публикация `/insulators` и `/nto/vision/debug_image`. |
| [`src/nto_powerline_mission/`](../src/nto_powerline_mission/) | ROS 2 пакет полёта: поиск ЛЭП, обследование опор с лицевой стороны, сервисы Старт / Стоп / Kill Switch. |
| [`src/nto_powerline_web/`](../src/nto_powerline_web/) | ROS 2 пакет веб-интерфейса: HTTP/SSE сервер на порту `8080` и панель управления в стиле барокко. |
| [`src/nto_powerline_bringup/`](../src/nto_powerline_bringup/) | Единая точка запуска (`launch/mission.launch.py`, `config/mission_params.yaml`). |
| [`scripts/run-test-mission.sh`](../scripts/run-test-mission.sh) | Запуск базовых тестовых миссий ([`base_tests/takeoff.py`](../scripts/base_tests/takeoff.py), [`base_tests/square.py`](../scripts/base_tests/square.py), [`check_camera.py`](../scripts/check_camera.py)). |
| [`models/nto_tower/`](../models/nto_tower/) | Модель опоры для Gazebo (`model.sdf`, `model.config`, OBJ-меши). |
| [`models/nto_aruco/`](../models/nto_aruco/) | Текстура поля ArUco-маркеров `13.6 × 13.6` м. |
| [Первый чекпоинт](checkpoint-1.md) | Критерии обследования одной опоры и воспроизведение записи кодом из истории Git. |

## Координаты и топики

1. **Нижняя камера** публикует в `/main_camera/camera/{image_raw,camera_info}`. Узлы Clover2 используют карту `config/nto_aruco.yaml` и публикуют позу `/aruco_tracker/pose` в `map` (`aruco_map`).
2. **Фронтальная камера** публикует в `/front_camera/camera/{image_raw,camera_info}`.
3. **Связь систем координат**: плоскость `aruco_plane` в Gazebo занимает `[-13.6, 0.0] × [-13.6, 0.0]` м, а маркеры `0..13` в `aruco_map` соответствуют преобразованию `x_aruco = -x_gz - 0.2`, `y_aruco = -y_gz - 0.2`.
4. **Локальная система опоры**: начало в центре основания, лицевая сторона (синяя табличка) направлена по `−Y`, траверсы идут вдоль `X`. Номера изоляторов: `1` — верхний правый при взгляде на табличку, далее против часовой стрелки (`2`, `3`, `4`).
5. **Контракт `/insulators`**: JSON в `std_msgs/msg/String`, ключ обновления — `(tower_id, number)`.
6. **Эталонные данные** (`config/world_ground_truth.json`) используются для проверки точности. Веб-панель строит схему проводов между одноимёнными изоляторами соседних обнаруженных опор по данным `/insulators`.
