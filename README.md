# NTO-LR-Mops-67 — Мониторинг ЛЭП (НТО)

Репозиторий решения задачи [«A. Почти как на финале»](task.md) для симулятора Gazebo Harmonic + ROS 2 Jazzy + Clover2.

## Документация

- [Условие и критерии оценивания](task.md)
- [Архитектура и карта файлов](docs/ARCHITECTURE.md)
- [Настройка окружения и VM](docs/HANDOFF.md)
- [Спецификация первого чекпоинта](docs/checkpoint-1.md)

## Быстрый старт

### 1. Клонирование и среда

Среда проекта: **Ubuntu 24.04**, **ROS 2 Jazzy**, **Gazebo Harmonic**, **Clover2** (в Dev Container или Linux VM).

```bash
git clone https://github.com/krisikas/NTO-LR-Mops-67.git
cd NTO-LR-Mops-67
```

Подробности по установке Clover2, Dev Container и UTM/VM см. в [docs/HANDOFF.md](docs/HANDOFF.md).

### 2. Настройка симулятора

Скрипт проверяет окружение Clover2, расширяет карту ArUco (196 маркеров, 13,6 × 13,6 м) и собирает базовую модель опоры:

```bash
bash scripts/setup_simulator.sh
```

### 3. Генерация случайного мира ЛЭП

Скрипт размещает 3 опоры, 12 изоляторов (с гарантией наличия чёрного, коричневого и красного цветов) и 2 пролёта по 4 провода в [worlds/nto_world.sdf](worlds/nto_world.sdf), а эталонные данные сохраняет отдельно в `config/world_ground_truth.json`:

```bash
python3 scripts/generate_world.py
# или с фиксированным seed для воспроизводимости:
python3 scripts/generate_world.py --seed 42
```

### 4. Сборка ROS 2 пакетов

```bash
bash scripts/build_workspace.sh
```

### 5. Запуск симулятора и миссии

В **первом терминале** запустите Gazebo с нижней и фронтальной камерами и Foxglove Bridge (`ws://127.0.0.1:8765`):

```bash
bash scripts/run-simulation.sh
```

Дождитесь сообщения `Ready for takeoff!` и загрузки 196 маркеров.

Во **втором терминале** запустите единую точку запуска миссии (`nto_powerline_bringup` — CV, планировщик полёта и веб-интерфейс на `http://127.0.0.1:8080/`):

```bash
bash scripts/run-mission.sh
# опционально с записью MCAP:
bash scripts/run-mission.sh record_bag:=true
```

Для базовой проверки взлёта/квадрата/камер без миссии доступен отдельный скрипт:

```bash
bash scripts/run-test-mission.sh takeoff
# варианты: takeoff | square | camera [main_camera|front_camera]
```

> Предыдущая реализация миссии первого чекпоинта временно вынесена в каталог [legacy_checkpoint1/](legacy_checkpoint1/).
