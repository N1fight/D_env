"""
metrics_collector.py
====================
Сбор метрик эпизода и сериализация для модуля окружения.

Назначение
----------
* Накапливать объекты ``StepInfo`` за каждый шаг в течение эпизода.
* Обобщать их в датакласс ``EpisodeMetrics`` по завершении эпизода.
* Сериализовать в JSON, чтобы модуль Database мог сохранять результаты,
  не импортируя ничего из этого пакета.
* Разбирать ``tripinfo.xml`` из SUMO для получения истинной статистики по
  каждому транспортному средству, дополняющей данные TraCI реального времени.

Модулю Database достаточно вызвать::

    metrics = env.collect_episode_metrics()
    metrics.to_json()          # -> str, готово к INSERT
    metrics.save(path)         # -> записывает JSON файл
"""

from __future__ import annotations

import json
import xml.etree.ElementTree as ET
from dataclasses import asdict, dataclass, field
from datetime import datetime, timezone
from pathlib import Path
from typing import TYPE_CHECKING

from config import METRICS_DIR, TRIPINFO_XML

if TYPE_CHECKING:
    from traffic_env import StepInfo


# ---------------------------------------------------------------------------
# Модель данных
# ---------------------------------------------------------------------------

@dataclass
class EpisodeMetrics:
    """
    Агрегированная статистика для одного эпизода симуляции.

    Все поля — простые типы Python (int, float, str, list), поэтому
    датакласс можно тривиально сериализовать в JSON и вставить в любую
    схему базы данных без зависимостей от ORM.
    """
    episode_id:        str   = ""
    timestamp_utc:     str   = ""

    # Длительность
    total_steps:       int   = 0
    sim_duration_s:    float = 0.0

    # Пропускная способность
    vehicles_arrived:  int   = 0
    vehicles_total:    int   = 0
    arrival_rate:      float = 0.0     # транспортных средств / секунду

    # Время ожидания / задержки (чем меньше, тем лучше)
    mean_waiting_time: float = 0.0    # секунд на транспортное средство
    max_waiting_time:  float = 0.0
    total_waiting_time:float = 0.0

    # Длины очередей
    mean_queue_length: float = 0.0    # транспортных средств за шаг
    max_queue_length:  float = 0.0

    # Награда
    total_reward:      float = 0.0
    mean_reward:       float = 0.0

    # Данные поездок отдельных ТС (из tripinfo.xml)
    trip_durations:    list[float] = field(default_factory=list)
    trip_delays:       list[float] = field(default_factory=list)

    def to_dict(self) -> dict:
        """Возвращает простой словарь, пригодный для JSON-сериализации."""
        d = asdict(self)
        # Исключаем большие массивы поездок из сводного словаря для вставки в БД;
        # они сохраняются отдельно в JSON-файле.
        d.pop("trip_durations", None)
        d.pop("trip_delays",    None)
        return d

    def to_json(self, *, indent: int = 2) -> str:
        """Сериализует полный объект метрик (включая массивы поездок) в JSON."""
        return json.dumps(asdict(self), indent=indent)

    def save(self, directory: Path | None = None) -> Path:
        """
        Записывает JSON метрик в *directory* (по умолчанию: ``config.METRICS_DIR``).

        Возвращает путь записанного файла.
        """
        out_dir = Path(directory) if directory else METRICS_DIR
        out_dir.mkdir(parents=True, exist_ok=True)
        path = out_dir / f"{self.episode_id}.json"
        path.write_text(self.to_json(), encoding="utf-8")
        return path


# ---------------------------------------------------------------------------
# Сборщик
# ---------------------------------------------------------------------------

class MetricsCollector:
    """
    Накапливает данные на уровне шагов и создаёт сводку ``EpisodeMetrics``.

    Жизненный цикл::

        collector.reset()                  # начало эпизода
        for each step:
            collector.record_step(info)    # вызывается KaliningradTrafficEnv
        metrics = collector.summarise()    # конец эпизода
    """

    def __init__(self) -> None:
        self.reset()

    def reset(self) -> None:
        """Очищает все накопленные данные для нового эпизода."""
        self._steps:      list[int]   = []
        self._waits:      list[float] = []
        self._queues:     list[float] = []
        self._arrived:    list[int]   = []
        self._rewards:    list[float] = []
        self._episode_id: str = _make_episode_id()

    def record_step(self, info: "StepInfo", reward: float = 0.0) -> None:
        """
        Добавляет метрики одного шага.

        Параметры
        ----------
        info : StepInfo
            Словарь информации, возвращаемый ``KaliningradTrafficEnv.step()``.
        reward : float
            Скалярная награда за этот шаг.
        """
        self._steps.append(info.step)
        self._waits.append(info.total_waiting)
        self._queues.append(info.total_queue)
        self._arrived.append(info.vehicles_arrived)
        self._rewards.append(reward)

    def summarise(self) -> EpisodeMetrics:
        """
        Агрегирует все записанные шаги в объект ``EpisodeMetrics``.

        Также разбирает ``tripinfo.xml``, если он существует, добавляя
        массивы длительности и задержек по каждому ТС.
        """
        n = max(len(self._steps), 1)

        total_arrived = sum(self._arrived)
        sim_duration  = float(max(self._steps, default=0))

        metrics = EpisodeMetrics(
            episode_id        = self._episode_id,
            timestamp_utc     = datetime.now(timezone.utc).isoformat(),
            total_steps       = n,
            sim_duration_s    = sim_duration,
            vehicles_arrived  = total_arrived,
            arrival_rate      = total_arrived / sim_duration if sim_duration > 0 else 0.0,
            mean_waiting_time = _safe_mean(self._waits),
            max_waiting_time  = max(self._waits, default=0.0),
            total_waiting_time= sum(self._waits),
            mean_queue_length = _safe_mean(self._queues),
            max_queue_length  = max(self._queues, default=0.0),
            total_reward      = sum(self._rewards),
            mean_reward       = _safe_mean(self._rewards),
        )

        # Обогащаем данными по отдельным ТС из выходного файла SUMO
        if TRIPINFO_XML.exists():
            durations, delays = _parse_tripinfo(TRIPINFO_XML)
            metrics.trip_durations = durations
            metrics.trip_delays    = delays

        return metrics


# ---------------------------------------------------------------------------
# Вспомогательные функции
# ---------------------------------------------------------------------------

def _make_episode_id() -> str:
    """Генерирует сортируемый уникальный идентификатор эпизода."""
    return datetime.now(timezone.utc).strftime("ep_%Y%m%d_%H%M%S_%f")


def _safe_mean(values: list[float]) -> float:
    return sum(values) / len(values) if values else 0.0


def _parse_tripinfo(path: Path) -> tuple[list[float], list[float]]:
    """
    Разбирает SUMO ``tripinfo.xml`` для получения длительности и timeLoss
    для каждого транспортного средства.

    Параметры
    ----------
    path : Path
        Путь к ``tripinfo.xml``.

    Возвращает
    -------
    durations : list[float]   – длительность поездки в секундах для каждого ТС.
    delays    : list[float]   – timeLoss (дополнительное время по сравнению
                                со свободным потоком) на каждое ТС.
    """
    durations: list[float] = []
    delays:    list[float] = []
    try:
        tree = ET.parse(path)
        for trip in tree.iterfind("tripinfo"):
            dur = trip.get("duration")
            loss = trip.get("timeLoss")
            if dur is not None:
                durations.append(float(dur))
            if loss is not None:
                delays.append(float(loss))
    except ET.ParseError:
        pass   # файл может быть неполным, если симуляция была прервана
    return durations, delays