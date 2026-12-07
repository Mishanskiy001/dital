# Автономная инспекция ЛЭП на Клевер 5

Проект для автономного облёта линии электропередачи (ЛЭП), определения координат опор и диагностики состояния изоляторов на платформе **COEX Клевер 5** (**Ubuntu 24.04 / ROS 2 Jazzy / Gazebo Sim 8 Harmonic / PX4 SITL**) с веб-интерфейсом оператора.

## Быстрый старт на чистой ВМ

### 1. Клонирование репозитория

```bash
git clone https://github.com/Mishanskiy001/dital.git
cd dital
```

> Если репозиторий клонировался не в `~`, подставьте свой путь к папке `dital` вместо `~/dital` в командах для новых терминалов ниже.

### 2. Настройка симулятора

Установите зависимости, сгенерируйте расширенное ArUco-поле (`4X4_1000`, 365 маркеров, 18,36 × 18,36 м), включите фронтальную камеру в пакетах `clover2` и подключите окружение в `~/.bashrc`:

```bash
bash scripts/setup_sim.sh
source scripts/env.sh
```

> Скрипт `setup_sim.sh` идемпотентный: при отсутствии беспарольного `sudo` в интерактивном терминале он запросит пароль для установки системных пакетов.

### 3. Подготовка моделей и генерация случайного мира ЛЭП

```bash
python3 scripts/prepare_lep_models.py
python3 scripts/generate_lep_world.py
```

Дополнительные опции генератора:

```bash
python3 scripts/generate_lep_world.py --seed 42   # воспроизводимая конфигурация ЛЭП по seed
python3 scripts/generate_lep_world.py --clear     # удалить опоры, изоляторы и провода из мира
```

> После повторного запуска `generate_lep_world.py` перезапустите Gazebo (шаг 4) и обновите страницу в браузере, чтобы карта проводов совпадала с миром симулятора.

### 4. Запуск симулятора Gazebo

В первом терминале запустите симулятор с графическим интерфейсом:

```bash
cd ~/dital
source scripts/env.sh
ros2 launch clover2_sim gz_simple.launch.py gui:=true
```

### 5. Запуск веб-интерфейса и мониторинг `/insulators`

Во втором терминале запустите веб-сервер:

```bash
cd ~/dital
source scripts/env.sh
python3 web/app.py --host 0.0.0.0 --port 8080
```

Откройте в браузере `http://<IP_ВМ>:8080` (или `http://localhost:8080` локально на ВМ). В интерфейсе доступны:

- **Старт** — запуск автономной миссии облёта через `/mission/start` (если `src/lep_inspector_node.py` ещё не запущена, веб-сервер запустит её автоматически с флагом `--auto-start` и записью лога в `/tmp/lep_inspector_web.log`);
- **Стоп** — прерывание миссии через `/mission/stop` и перевод дрона в посадку;
- **Kill switch** — аварийная остановка через `/mission/kill` (с резервным принудительным дизармом `MAV_CMD_COMPONENT_ARM_DISARM` и остановкой процесса ноды);
- **2D-карта и таблица** — отображение сетки `map`, слоя ArUco-маркеров, схемы проводов, траектории дрона и обнаруженных опор с изоляторами.

Просмотр потока обнаружений в терминале (в третьем терминале):

```bash
cd ~/dital
source scripts/env.sh
ros2 topic echo /insulators
```

### 6. Запуск ноды обследования без веб-интерфейса

При запущенном симуляторе (шаг 4) ноду инспекции можно запустить напрямую из CLI:

```bash
cd ~/dital
source scripts/env.sh
python3 src/lep_inspector_node.py --auto-start
```

Для статической проверки интерфейса без запущенного ROS 2 можно использовать `cd ~/dital && python3 web/app.py --no-ros`.

## Таблица состояний изоляторов

Нумерация изоляторов на опоре (`1–4`) задаётся при взгляде на лицевую сторону опоры с синей табличкой: `1` — верхний правый, `2` — верхний левый, `3` — нижний левый, `4` — нижний правый.

| Цвет (`color`) | Название (`color_ru`) | Состояние (`state`) |
| --- | --- | --- |
| `black` | Чёрный | Исправен |
| `brown` | Коричневый | Износ |
| `red` | Красный | Дефект |

## Формат сообщений `/insulators`

Топик `/insulators` публикует `std_msgs/msg/String` (QoS: `RELIABLE`, `TRANSIENT_LOCAL`) с JSON:

```json
{
  "frame_id": "map",
  "timestamp_sec": 42.15,
  "mission_state": "RUNNING",
  "towers_count": 3,
  "insulators_count": 12,
  "towers": [
    {
      "tower_id": "tower_1",
      "x": 1.4,
      "y": -2.4,
      "front_yaw_deg": 12.5
    }
  ],
  "insulators": [
    {
      "tower_id": "tower_1",
      "x": 1.4,
      "y": -2.4,
      "insulator_number": 1,
      "color": "red",
      "color_ru": "Красный",
      "state": "Дефект"
    }
  ]
}
```

Для управления и телеметрии также используются сервисы `/mission/start`, `/mission/stop`, `/mission/kill` (`std_srvs/srv/Trigger`) и топик `/mission/status` (`std_msgs/msg/String`).

## Структура репозитория

- `src/lep_inspector_node.py` — ROS 2 нода автономного облёта ЛЭП, триангуляции опор, классификации изоляторов и управления миссией.
- `web/app.py` — FastAPI + `uvicorn` сервер со встроенной ROS 2 нодой, REST API (`/api/world`, `/api/state`, `/api/mission/{start,stop,kill}`) и WebSocket (`/ws`).
- `web/static/` (`index.html`, `style.css`, `app.js`) — веб-интерфейс оператора без внешних CDN-зависимостей.
- `scripts/setup_sim.sh` — установка зависимостей, генерация ArUco-поля, патч симулятора и настройка `~/.bashrc`.
- `scripts/env.sh` — настройка переменных окружения ROS 2 Jazzy, воркспейса `clover2-dev` и `GZ_SIM_RESOURCE_PATH`.
- `scripts/generate_aruco_field.py` — генератор текстуры и карты `config/nto_stage1_map.yaml`.
- `scripts/patch_clover2_sim.py` — патчер launch-файлов `clover2_sim` и `clover2_gz_sim` (поддерживает откат `--restore`).
- `scripts/prepare_lep_models.py` — подготовка 3D-моделей опоры и изоляторов под SDF 1.9.
- `scripts/generate_lep_world.py` — генератор случайной конфигурации ЛЭП (3 опоры, 12 изоляторов, 2 пролёта проводов).
- `models/` — 3D-модели Gazebo (`aruco_field_16x16`, `lep_tower`, `lep_insulator_*`, `lep_span_*`).
- `config/` — конфигурация ArUco-карты (`nto_stage1_map.yaml`), схема проводов для UI (`world_wires.json`), параметры сгенерированного мира (`world_ground_truth.yaml`) и манифест симулятора (`stage1_contract.yaml`).
- `requirements.txt` — Python-зависимости, совместимые с системным NumPy 1.x и `ros-jazzy-cv-bridge`.

## Откат патчей симулятора `clover2`

```bash
cd ~/dital
source scripts/env.sh
python3 scripts/patch_clover2_sim.py --restore
python3 scripts/generate_aruco_field.py --restore
```

## Видео демонстрации

https://drive.google.com/drive/folders/1XxooJZOHfhTLdgPiHHu1wTNtcxRCbeEk
