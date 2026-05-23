# kaliningrad_env – Модуль окружения

**Система управления светофорами на основе RL | Бакалаврская работа**

---

## Структура файлов


```
kaliningrad_env/
├── __init__.py              # публичный реэкспорт для Агента / Тестового набора
├── config.py                # ВСЕ константы, пути, гиперпараметры RL
├── sumo_env.py              # определение SUMO_HOME + руководство по установке
├── osm_downloader.py        # Overpass API -> kaliningrad.osm
├── network_builder.py       # netconvert  -> kaliningrad.net.xml
├── demand_generator.py      # randomTrips -> kaliningrad.rou.xml + .sumocfg
├── simulation_runner.py     # однократный запуск с GUI / без окна (на этапе сборки)
├── traffic_env.py           # KaliningradTrafficEnv <-- основной интерфейс RL
├── baseline_controller.py   # Базовые контроллеры FixedTime + MaxPressure
├── metrics_collector.py     # EpisodeMetrics + парсер tripinfo.xml
└── main.py                  # Точка входа CLI
```


### Карта модулей

| Модуль | Назначение |
|---|---|
| `config.py` | Единый источник истины для всех констант |
| `sumo_env.py` | Поиск установки SUMO |
| `osm_downloader.py` | Загрузка реальных данных OSM Калининграда |
| `network_builder.py` | Преобразование OSM -> дорожная сеть SUMO |
| `demand_generator.py` | Генерация спроса транспорта + запись `.sumocfg` |
| `simulation_runner.py` | Однократный запускатель SUMO (для визуального осмотра) |
| `traffic_env.py` | **RL-среда, совместимая с Gym** (используется Агентом) |
| `baseline_controller.py` | Базовые контроллеры с фиксированным временем и Max-Pressure (Тестовый набор) |
| `metrics_collector.py` | Статистика за эпизод + экспорт JSON (используется модулем Базы данных) |
| `main.py` | CLI: конвейер сборки + дополнительный демонстрационный прогон |

---

## Предварительные требования

```bash
pip install requests numpy
# SUMO >= 1.18: https://sumo.dlr.de/docs/Downloads.php
# Ubuntu: sudo apt install sumo sumo-tools && export SUMO_HOME=/usr/share/sumo
# macOS:  brew install sumo && export SUMO_HOME=/opt/homebrew/opt/sumo/share/sumo

## Prerequisites

```bash
pip install requests numpy
# SUMO >= 1.18: https://sumo.dlr.de/docs/Downloads.php
# Ubuntu: sudo apt install sumo sumo-tools && export SUMO_HOME=/usr/share/sumo
# macOS:  brew install sumo && export SUMO_HOME=/opt/homebrew/opt/sumo/share/sumo
```

---

## Использование

### Сборка файлов симуляции и открытие GUI

```bash
python main.py
```

### Безоконный базовый прогон (без окна, создаёт tripinfo.xml)

```bash
python main.py --nogui
```

### Сквозная демонстрация: сборка + один эпизод с FixedTime + вывод метрик

```bash
python main.py --demo
```

### Пропустить повторную загрузку OSM-файла

```bash
python main.py --skip-download
```

---

## Интеграция: компонент Агента

```python
from traffic_env import KaliningradTrafficEnv
from sumo_env import resolve_sumo_home

env = KaliningradTrafficEnv(sumo_home=resolve_sumo_home(), use_gui=False)
obs, info = env.reset()

while True:
    # obs is a flat np.float32 array (normalised queues, waits, phase one-hot)
    actions = agent.select_actions(obs, info)   # dict {tls_id: phase_index}
    obs, reward, done, _, step_info = env.step(actions)
    if done:
        break

metrics = env.collect_episode_metrics()   # -> EpisodeMetrics
env.close()
```

## Интеграция: модуль Базы данных

```python
from metrics_collector import EpisodeMetrics

# After the Agent calls env.collect_episode_metrics():
metrics: EpisodeMetrics = ...
db.insert(metrics.to_dict())     # flat dict of scalar KPIs
metrics.save()                   # also writes JSON to kaliningrad_sim/metrics/
```

## Интеграция: Тестовый набор

```python
from baseline_controller import FixedTimeController, MaxPressureController
from traffic_env import KaliningradTrafficEnv

env = KaliningradTrafficEnv(sumo_home=..., use_gui=False)

for Controller in [FixedTimeController, MaxPressureController]:
    ctrl = Controller()
    obs, info = env.reset()
    ctrl.reset()
    while True:
        actions = ctrl.select_actions(info)
        obs, reward, done, _, info_step = env.step(actions)
        if done:
            break
    print(env.collect_episode_metrics().to_dict())

env.close()
```

---

## Выходные файлы

Все сгенерированные файлы попадают в kaliningrad_sim/:

| Файл | Описание |
|---|---|
| `kaliningrad.osm` | Исходный XML OpenStreetMap |
| `kaliningrad.net.xml` | Дорожная сеть SUMO |
| `kaliningrad.trips.xml` | Абстрактные пары отправление/назначение |
| `kaliningrad.rou.xml` | Маршрутизированные поездки транспортных средств |
| `kaliningrad.sumocfg` | Конфигурация запуска SUMO |
| `tripinfo.xml` | Статистика по каждому ТС (отправление, прибытие, ожидание, timeLoss) |
| `summary.xml` | 	Агрегированные KPI за каждый шаг |
| `metrics/<episode_id>.json` | Полный JSON EpisodeMetrics (читается модулем Базы данных) |
| `netconvert_errors.log` | Предупреждения конвертации |
