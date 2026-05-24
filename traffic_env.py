"""
traffic_env.py
==============
Среда RL, совместимая с Gymnasium, для смешанной транспортной симуляции SUMO.

Расширение версии только для легковых автомобилей с поддержкой автобусов и трамваев,
а также формированием вознаграждения с приоритетом транзита (Transit Signal Priority, TSP).

Пространство наблюдений
-----------------
Для каждого светофорированного пересечения (TLS) агент получает:

    [queue_car_0  … queue_car_N,    нормализованные остановившиеся легковые ТС
     queue_pt_0   … queue_pt_N,     нормализованные остановившиеся ТС общественного транспорта
                                    (автобусы + трамваи, объединённые по полосам)
     wait_car_0   … wait_car_N,     нормализованное время ожидания легковых ТС по полосам
     wait_pt_0    … wait_pt_N,      нормализованное время ожидания ОТ по полосам
     phase_oh_0   … phase_oh_P]     one-hot кодировка текущей фазы

Все массивы полос дополняются нулями до MAX_LANES_PER_TLS.
Общая размерность = N_tls × (4 × MAX_LANES_PER_TLS + N_phases_per_tls).

Пространство действий
-------------
Не изменилось: Discrete(num_phases) для каждого перекрёстка.

Вознаграждение
------
    r = w_wait  × ΔW_car
      + w_queue × ΔQ_total
      + w_tp    × T
      + Σ TSP_penalty(bus_i)   для автобусов, ожидающих > TSP_THRESHOLD секунд
      + Σ TSP_penalty(tram_j)  для трамваев, ожидающих > TSP_THRESHOLD секунд

Штрафы TSP дают агенту стимул приоритизировать общественный транспорт,
что является стандартной практикой в современных адаптивных системах управления светофорами.
"""

from __future__ import annotations

import subprocess
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np

from config import (
    CFG_FILE,
    MAX_LANES_PER_TLS,
    MAX_QUEUE_LENGTH,
    MAX_WAITING_TIME,
    MIN_GREEN,
    REWARD_TSP_BUS_PENALTY,
    REWARD_TSP_TRAM_PENALTY,
    REWARD_WEIGHT_QUEUE,
    REWARD_WEIGHT_THROUGHPUT,
    REWARD_WEIGHT_WAITING,
    TRACI_PORT,
    TSP_THRESHOLD,
    YELLOW_DURATION,
)
from metrics_collector import EpisodeMetrics, MetricsCollector
from sumo_utils import find_binary

# Строковые константы vClass SUMO, используемые для идентификации ТС общественного транспорта
_PT_CLASSES = {"bus", "tram", "rail_urban", "rail"}


# ---------------------------------------------------------------------------
# Датакласс: информационная структура для каждого шага
# ---------------------------------------------------------------------------

@dataclass
class StepInfo:
    """
    Вспомогательная информация, возвращаемая вместе с каждым вызовом ``step()``.

    Используется тестовым набором и записывается в модуль Database.
    Поля ``pt_waiting`` и ``tsp_penalty`` являются новыми в мультимодальной
    версии и отражают метрики, специфичные для общественного транспорта.
    """
    step:             int   = 0
    total_waiting:    float = 0.0   # суммарное время ожидания: все ТС
    pt_waiting:       float = 0.0   # суммарное время ожидания: только автобусы + трамваи
    tsp_penalty:      float = 0.0   # компонента TSP штрафа вознаграждения на этом шаге
    total_queue:      float = 0.0   # остановившиеся ТС: все классы
    vehicles_arrived: int   = 0
    vehicles_running: int   = 0
    tls_ids:          list  = field(default_factory=list)


# ---------------------------------------------------------------------------
# Основной класс среды
# ---------------------------------------------------------------------------

class KaliningradTrafficEnv:
    """
    Среда в стиле Gymnasium для RL-управления смешанным транспортным потоком.

    Поддерживает легковые автомобили, автобусы и трамваи. Приоритет транзита (TSP)
    реализован как дополнительные слагаемые в функции вознаграждения, которые штрафуют
    удержание ТС общественного транспорта на красном свете дольше, чем
    ``config.TSP_THRESHOLD`` секунд.

    Параметры
    ----------
    sumo_home : Path
        Проверенный корневой каталог установки SUMO.
    use_gui : bool
        Запускать sumo-gui вместо консольного sumo.
    port : int
        TCP-порт TraCI.
    step_length : float
        Время симуляции на один вызов simulationStep() (секунды).
    action_step : int
        Количество шагов симуляции между решениями агента.
    enable_tsp : bool
        Если True (по умолчанию) включать TSP-штрафы в сигнал вознаграждения.
        Установите False для абляционных исследований (сравнение простого агента и агента с TSP).
    """

    metadata = {"render_modes": ["human"]}

    def __init__(
        self,
        sumo_home: Path,
        *,
        use_gui:     bool  = False,
        port:        int   = TRACI_PORT,
        step_length: float = 1.0,
        action_step: int   = 5,
        enable_tsp:  bool  = True,
    ) -> None:
        self._sumo_home   = sumo_home
        self._use_gui     = use_gui
        self._port        = port
        self._step_length = step_length
        self._action_step = action_step
        self._enable_tsp  = enable_tsp

        self._traci   = self._import_traci()
        self._process: subprocess.Popen | None = None

        # Заполняется после reset()
        self._tls_ids:    list[str]      = []
        self._tls_phases: dict[str, int] = {}
        self._sim_step:   int   = 0
        self._prev_wait:  float = 0.0
        self._prev_queue: float = 0.0
        self._arrived:    int   = 0

        self.observation_space: dict | None = None
        self.action_space:      dict | None = None

        self._metrics = MetricsCollector()

    # ------------------------------------------------------------------
    # Интерфейс Gym
    # ------------------------------------------------------------------

    def reset(self, *, seed: int | None = None) -> tuple[np.ndarray, dict]:
        """
        Запускает (или перезапускает) симуляцию SUMO и возвращает начальное наблюдение.

        Возвращает
        -------
        obs : np.ndarray
            Плоский float32 вектор наблюдения.
        info : dict
            ``tls_ids``, ``tls_phases``, флаг ``multimodal``.
        """
        self.close()

        self._launch_sumo()
        self._traci.init(self._port)

        self._tls_ids = list(self._traci.trafficlight.getIDList())
        self._tls_phases = {
            tls: len(self._traci.trafficlight.getAllProgramLogics(tls)[0].phases)
            for tls in self._tls_ids
        }

        obs_size = self._obs_size()
        self.observation_space = {
            "shape": (obs_size,),
            "dtype": np.float32,
            "low":   0.0,
            "high":  1.0,
        }
        self.action_space = {
            "n":    sum(self._tls_phases.values()),
            "tls":  self._tls_ids,
            "dims": [self._tls_phases[t] for t in self._tls_ids],
        }

        self._sim_step   = 0
        self._prev_wait  = 0.0
        self._prev_queue = 0.0
        self._arrived    = 0
        self._metrics.reset()

        obs = self._get_observation()
        info = {
            "tls_ids":     self._tls_ids,
            "tls_phases":  self._tls_phases,
            "multimodal":  True,
            "tsp_enabled": self._enable_tsp,
        }
        return obs, info

    def step(
        self,
        actions: dict[str, int],
    ) -> tuple[np.ndarray, float, bool, bool, StepInfo]:
        """
        Применяет действия над светофорами и продвигает симуляцию.

        Параметры
        ----------
        actions : dict[str, int]
            ``{tls_id: phase_index}`` для каждого управляемого перекрёстка.

        Возвращает
        -------
        obs, reward, terminated, truncated, info
        """
        self._apply_yellow_transitions(actions)
        self._apply_green_phases(actions)

        for _ in range(self._action_step):
            self._traci.simulationStep()
            self._sim_step += 1

        obs          = self._get_observation()
        reward, info = self._compute_reward()
        terminated   = self._traci.simulation.getMinExpectedNumber() == 0

        self._metrics.record_step(info)
        return obs, reward, terminated, False, info

    def close(self) -> None:
        """Отключает TraCI и завершает подпроцесс SUMO."""
        try:
            self._traci.close()
        except Exception:
            pass
        if self._process is not None:
            self._process.terminate()
            try:
                self._process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                self._process.kill()
            self._process = None

    def collect_episode_metrics(self) -> EpisodeMetrics:
        """Возвращает агрегированные метрики эпизода для модуля Database."""
        return self._metrics.summarise()

    # ------------------------------------------------------------------
    # Наблюдение (мультимодальное: легковые + ОТ раздельно)
    # ------------------------------------------------------------------

    def _get_observation(self) -> np.ndarray:
        """
        Строит плоский нормализованный вектор наблюдения для всех управляемых TLS.

        Структура на одно пересечение (все значения ∈ [0, 1])::

            [q_car_0…q_car_N,   длины очередей – только легковые
             q_pt_0 …q_pt_N,    длины очередей – автобусы + трамваи
             w_car_0…w_car_N,   время ожидания – только легковые
             w_pt_0 …w_pt_N,    время ожидания – автобусы + трамваи
             phase_oh_0…phase_oh_P]

        Разделение очередей легковых и ОТ позволяет агенту изучать поведение TSP:
        когда очередь ОТ ненулевая, а очередь легковых мала, назначение зелёной фазы
        на полосу ОТ даёт более высокое вознаграждение.
        """
        parts = []
        for tls in self._tls_ids:
            lanes     = self._traci.trafficlight.getControlledLanes(tls)
            n_phases  = self._tls_phases[tls]
            cur_phase = self._traci.trafficlight.getPhase(tls)

            q_car = np.zeros(len(lanes), dtype=np.float32)
            q_pt  = np.zeros(len(lanes), dtype=np.float32)
            w_car = np.zeros(len(lanes), dtype=np.float32)
            w_pt  = np.zeros(len(lanes), dtype=np.float32)

            for i, lane in enumerate(lanes):
                for veh_id in self._traci.lane.getLastStepVehicleIDs(lane):
                    speed  = self._traci.vehicle.getSpeed(veh_id)
                    wait   = self._traci.vehicle.getWaitingTime(veh_id)
                    v_class = self._traci.vehicle.getVehicleClass(veh_id)
                    halting = speed < 0.1

                    if v_class in _PT_CLASSES:
                        if halting:
                            q_pt[i] += 1.0
                        w_pt[i] += wait
                    else:
                        if halting:
                            q_car[i] += 1.0
                        w_car[i] += wait

            # Нормализация и дополнение до фиксированной длины
            parts.extend([
                _pad(np.clip(q_car / MAX_QUEUE_LENGTH, 0, 1), MAX_LANES_PER_TLS),
                _pad(np.clip(q_pt  / MAX_QUEUE_LENGTH, 0, 1), MAX_LANES_PER_TLS),
                _pad(np.clip(w_car / MAX_WAITING_TIME, 0, 1), MAX_LANES_PER_TLS),
                _pad(np.clip(w_pt  / MAX_WAITING_TIME, 0, 1), MAX_LANES_PER_TLS),
            ])

            # One-hot кодировка фазы
            phase_oh = np.zeros(n_phases, dtype=np.float32)
            phase_oh[cur_phase] = 1.0
            parts.append(phase_oh)

        return np.concatenate(parts).astype(np.float32)

    def _obs_size(self) -> int:
        """Полная длина плоского вектора наблюдения."""
        # 4 группы признаков полос (q_car, q_pt, w_car, w_pt) + one-hot фазы
        per_tls = 4 * MAX_LANES_PER_TLS
        phases  = sum(self._tls_phases.values())
        return len(self._tls_ids) * per_tls + phases

    # ------------------------------------------------------------------
    # Вознаграждение (с TSP-формированием)
    # ------------------------------------------------------------------

    def _compute_reward(self) -> tuple[float, StepInfo]:
        """
        Вычисляет формированное вознаграждение, включая опциональный приоритет транзита.

        Базовое вознаграждение
        -----------
        r_base = w_wait × ΔW_all + w_queue × ΔQ_total + w_tp × T

        Штраф TSP
        -----------
        Для каждого ТС общественного транспорта, чьё накопленное время ожидания
        превышает TSP_THRESHOLD, добавляется дополнительный штраф, пропорциональный
        превышению. Вес штрафа различается для автобусов и трамваев
        (трамваи имеют больший вес: длиннее, больше пассажиров, сложнее перенаправить).

        Возвращает
        -------
        reward : float
        info : StepInfo
        """
        total_wait  = 0.0
        pt_wait     = 0.0
        total_queue = 0.0
        tsp_penalty = 0.0

        for veh_id in self._traci.vehicle.getIDList():
            speed   = self._traci.vehicle.getSpeed(veh_id)
            wait    = self._traci.vehicle.getWaitingTime(veh_id)
            v_class = self._traci.vehicle.getVehicleClass(veh_id)

            total_wait  += wait
            if speed < 0.1:
                total_queue += 1.0

            if self._enable_tsp and v_class in _PT_CLASSES:
                pt_wait += wait
                excess   = max(0.0, wait - TSP_THRESHOLD)
                if excess > 0:
                    if v_class == "tram":
                        tsp_penalty += REWARD_TSP_TRAM_PENALTY * excess
                    else:
                        tsp_penalty += REWARD_TSP_BUS_PENALTY  * excess

        arrived_now = self._traci.simulation.getArrivedNumber()
        self._arrived += arrived_now

        reward = (
            REWARD_WEIGHT_WAITING    * (total_wait  - self._prev_wait)
            + REWARD_WEIGHT_QUEUE    * (total_queue - self._prev_queue)
            + REWARD_WEIGHT_THROUGHPUT * arrived_now
            + tsp_penalty
        )

        self._prev_wait  = total_wait
        self._prev_queue = total_queue

        info = StepInfo(
            step             = self._sim_step,
            total_waiting    = total_wait,
            pt_waiting       = pt_wait,
            tsp_penalty      = tsp_penalty,
            total_queue      = total_queue,
            vehicles_arrived = arrived_now,
            vehicles_running = self._traci.simulation.getMinExpectedNumber(),
            tls_ids          = list(self._tls_ids),
        )
        return reward, info

    # ------------------------------------------------------------------
    # Вспомогательные методы управления светофорами
    # ------------------------------------------------------------------

    def _apply_yellow_transitions(self, actions: dict[str, int]) -> None:
        """
        Вставляет жёлтые фазы, когда агент переключается на другую фазу.

        Строка жёлтого состояния синтезируется заменой G/g на y в текущем
        состоянии фазы, что предотвращает одновременное появление конфликтующих
        зелёных фаз и избегает артефактов столкновений в SUMO.
        """
        for tls, target_phase in actions.items():
            cur_phase = self._traci.trafficlight.getPhase(tls)
            if cur_phase == target_phase:
                continue
            logics = self._traci.trafficlight.getAllProgramLogics(tls)
            state  = logics[0].phases[cur_phase].state
            yellow = state.replace("G", "y").replace("g", "y")
            self._traci.trafficlight.setRedYellowGreenState(tls, yellow)
            for _ in range(YELLOW_DURATION):
                self._traci.simulationStep()
                self._sim_step += 1

    def _apply_green_phases(self, actions: dict[str, int]) -> None:
        """Устанавливает выбранную зелёную фазу на каждом управляемом пересечении."""
        for tls, phase in actions.items():
            self._traci.trafficlight.setPhase(tls, phase)

    # ------------------------------------------------------------------
    # Управление процессом SUMO
    # ------------------------------------------------------------------

    def _launch_sumo(self) -> None:
        """Запускает бинарный файл SUMO как фоновый подпроцесс."""
        binary_name = "sumo-gui" if self._use_gui else "sumo"
        binary      = find_binary(binary_name, self._sumo_home)
        cmd = [
            str(binary),
            "-c",                    str(CFG_FILE),
            "--remote-control-port", str(self._port),
            "--step-length",         str(self._step_length),
            "--no-warnings",         "true",
            "--collision.action",    "warn",
        ]
        self._process = subprocess.Popen(
            cmd,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
        time.sleep(1.0)

    # ------------------------------------------------------------------
    # Статические вспомогательные методы
    # ------------------------------------------------------------------

    @staticmethod
    def _import_traci():
        """Импортирует модуль TraCI или завершает работу с понятным сообщением."""
        try:
            import traci  # type: ignore
            return traci
        except ImportError:
            print("[x] Не удалось импортировать 'traci'.")
            print("    Добавьте инструменты SUMO в PYTHONPATH:")
            print("      export PYTHONPATH=$SUMO_HOME/tools:$PYTHONPATH")
            sys.exit(1)


# ---------------------------------------------------------------------------
# Утилита
# ---------------------------------------------------------------------------

def _pad(arr: np.ndarray, length: int) -> np.ndarray:
    """Дополняет нулями или обрезает *arr* до точной длины *length*."""
    if len(arr) >= length:
        return arr[:length]
