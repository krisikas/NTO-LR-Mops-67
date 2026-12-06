# Команда Mops-67

## Видео прохождения миссии

На записи показаны настройка проекта, запуск симулятора Gazebo и выполнение миссии обследования ЛЭП. Результаты видны в веб-панели и в топике `/insulators`.  [Смотреть видео (MP4)](docs/examples/mission.mp4)

## 1. Установите симулятор

Тесты команды проводились в UTM на Apple Silicon с образом `simulator-arm64-0.1.0-dev.0+ffd69c2.qcow2`, последней версией симулятора на момент разработки.

Скачайте симулятор с официальной страницы. Для Mac с Apple Silicon импортируйте ARM64-образ в UTM. Для Windows x86_64 выберите готовый образ для VMware Workstation, для Linux — Dev Container. [Страница симулятора](https://klever-doc.tech/ru/p/simulator) · [Инструкции по установке](https://clover2.klever-doc.tech/ru/Simulator/Installation.html) · [Импорт QCOW2 в UTM](https://clover2.klever-doc.tech/ru/Simulator/Installation/UTM.html)

В готовом образе рабочее пространство Clover2 уже собрано. Для Dev Container сначала выполните загрузку зависимостей и сборку по инструкции Clover2. Все команды ниже выполняйте **в терминале гостевой Ubuntu или Dev Container**. Скрипты ищут Clover2 в `/home/dev/clover2-dev` и `~/clover2-dev`. Если рабочее пространство в другом месте, задайте `CLOVER2_WORKSPACE` в каждом терминале. [Инструкция для Dev Container](https://clover2.klever-doc.tech/ru/Simulator/Installation/DevContainer.html) · [Версии компонентов и настройка окружения](docs/HANDOFF.md)

## 2. Клонируйте проект и настройте симулятор

```bash
cd ~
git clone https://github.com/krisikas/NTO-LR-Mops-67.git
```

Настройка расширяет поле ArUco до 196 маркеров, генерирует базовую модель опоры и подключает `worlds/nto_world.sdf` к Clover2 через символическую ссылку.
```bash
cd ~/NTO-LR-Mops-67
bash scripts/setup_simulator.sh
```


## 3. Сгенерируйте мир ЛЭП

```bash
cd ~/NTO-LR-Mops-67
python3 scripts/generate_world.py
```

Генератор размещает три опоры, двенадцать изоляторов всех трёх цветов и два пролёта по четыре провода. Эталон сохраняется в `config/world_ground_truth.json`. Чтобы воспроизвести мир из примера ниже, выполните `python3 scripts/generate_world.py --seed 1874903322`.

## 4. Запустите симулятор и миссию

Скрипт запускает Gazebo, ноды обследования и веб-панель. При первом запуске и после изменения исходников он собирает пакеты ROS 2. Чтобы завершить работу симулятора и нод, нажмите Ctrl+C.

```bash
cd ~/NTO-LR-Mops-67
bash scripts/run-all.sh
```

## 5. Запустите полёт

Дождитесь сообщения `Ready for takeoff!` в терминале. Откройте http://127.0.0.1:8080/ внутри гостевой Ubuntu и нажмите **«Старт»**. Кнопка **«Стоп»** запрашивает посадку, а **«Kill Switch»** — аварийный дизарм.

Чтобы увидеть сообщения топика `/insulators`, выполните в отдельном терминале:
```bash
cd ~/NTO-LR-Mops-67
source scripts/source-clover2.sh
```

Активируйте окружуние, после чего:
```bash
ros2 topic echo /insulators --qos-durability transient_local
```

## 6. Пример результата

После завершения показанного полёта на панели отображаются три опоры и двенадцать изоляторов.

![Веб-панель после завершения миссии. На карте три опоры, счётчик показывает 12 изоляторов из 12.](docs/examples/web-interface.png)

Топик `/insulators` публикует JSON в поле `data` сообщения `std_msgs/msg/String`. Координаты `x` и `y` относятся к центру основания опоры в системе `aruco_map`. Ниже приведено полное сообщение после завершения показанного полёта. [Снимок сообщения](docs/examples/insulators-topic.png)

```json
{
  "frame_id": "aruco_map",
  "insulators": [
    {"tower_id": "tower_01", "number": 1, "x": 3.1662, "y": 10.0965, "color": "red", "state": "Дефект"},
    {"tower_id": "tower_01", "number": 2, "x": 3.1662, "y": 10.0965, "color": "black", "state": "Исправен"},
    {"tower_id": "tower_01", "number": 3, "x": 3.1662, "y": 10.0965, "color": "brown", "state": "Износ"},
    {"tower_id": "tower_01", "number": 4, "x": 3.1662, "y": 10.0965, "color": "brown", "state": "Износ"},
    {"tower_id": "tower_02", "number": 1, "x": 6.3319, "y": 8.9373, "color": "black", "state": "Исправен"},
    {"tower_id": "tower_02", "number": 2, "x": 6.3319, "y": 8.9373, "color": "black", "state": "Исправен"},
    {"tower_id": "tower_02", "number": 3, "x": 6.3319, "y": 8.9373, "color": "red", "state": "Дефект"},
    {"tower_id": "tower_02", "number": 4, "x": 6.3319, "y": 8.9373, "color": "black", "state": "Исправен"},
    {"tower_id": "tower_03", "number": 1, "x": 8.5848, "y": 7.47, "color": "red", "state": "Дефект"},
    {"tower_id": "tower_03", "number": 2, "x": 8.5848, "y": 7.47, "color": "brown", "state": "Износ"},
    {"tower_id": "tower_03", "number": 3, "x": 8.5848, "y": 7.47, "color": "brown", "state": "Износ"},
    {"tower_id": "tower_03", "number": 4, "x": 8.5848, "y": 7.47, "color": "brown", "state": "Износ"}
  ],
  "towers": [
    {
      "tower_id": "tower_01",
      "x": 3.1662,
      "y": 10.0965,
      "yaw": 1.1216,
      "front_normal": [0.9008, -0.4343],
      "samples": 106,
      "front_confirmed": true,
      "rear_confirmed": false,
      "insulators_count": 4
    },
    {
      "tower_id": "tower_02",
      "x": 6.3319,
      "y": 8.9373,
      "yaw": 1.134,
      "front_normal": [0.9061, -0.4231],
      "samples": 117,
      "front_confirmed": true,
      "rear_confirmed": false,
      "insulators_count": 4
    },
    {
      "tower_id": "tower_03",
      "x": 8.5848,
      "y": 7.47,
      "yaw": 1.1214,
      "front_normal": [0.9007, -0.4344],
      "samples": 105,
      "front_confirmed": true,
      "rear_confirmed": false,
      "insulators_count": 4
    }
  ]
}
```

## Модель опоры в Gazebo

![Решётчатая опора ЛЭП в Gazebo с синей табличкой, четырьмя изоляторами и проводами.](docs/examples/tower-in-gazebo.png)
