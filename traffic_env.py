"""
traffic_env.py
==============
Gymnasium-compatible RL Environment for mixed-mode SUMO traffic simulation.

Extended from the passenger-only version to support buses and trams, with
Transit Signal Priority (TSP) reward shaping.

Observation space
-----------------
For each signalised intersection (TLS) the agent receives:

    [queue_car_0  … queue_car_N,    normalised halting passenger vehicles
     queue_pt_0   … queue_pt_N,     normalised halting public-transport vehicles
                                     (buses + trams combined per lane)
     wait_car_0   … wait_car_N,     normalised car waiting time per lane
     wait_pt_0    … wait_pt_N,      normalised PT waiting time per lane
     phase_oh_0   … phase_oh_P]     one-hot current phase

All lane arrays are zero-padded to MAX_LANES_PER_TLS.
Total dimension = N_tls × (4 × MAX_LANES_PER_TLS + N_phases_per_tls).

Action space
------------
Unchanged: Discrete(num_phases) per intersection.

Reward
------
    r = w_wait  × ΔW_car
      + w_queue × ΔQ_total
      + w_tp    × T
      + Σ TSP_penalty(bus_i)   for buses waiting > TSP_THRESHOLD seconds
      + Σ TSP_penalty(tram_j)  for trams waiting > TSP_THRESHOLD seconds

TSP penalties give the agent an incentive to prioritise public transport,
which is standard practice in modern adaptive signal control systems.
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

# SUMO vClass strings used to identify public-transport vehicles
_PT_CLASSES = {"bus", "tram", "rail_urban", "rail"}


# ---------------------------------------------------------------------------
# Dataclass: per-step info dict
# ---------------------------------------------------------------------------

@dataclass
class StepInfo:
    """
    Auxiliary information returned alongside each ``step()`` call.

    Consumed by the Testing Suite and logged to the Database module.
    The ``pt_waiting`` and ``tsp_penalty`` fields are new in the multimodal
    version and reflect public-transport-specific metrics.
    """
    step:             int   = 0
    total_waiting:    float = 0.0   # sum of waiting times: all vehicles
    pt_waiting:       float = 0.0   # sum of waiting times: buses + trams only
    tsp_penalty:      float = 0.0   # TSP penalty component of reward this step
    total_queue:      float = 0.0   # halting vehicles: all classes
    vehicles_arrived: int   = 0
    vehicles_running: int   = 0
    tls_ids:          list  = field(default_factory=list)


# ---------------------------------------------------------------------------
# Main environment class
# ---------------------------------------------------------------------------

class KaliningradTrafficEnv:
    """
    Gymnasium-style environment for RL-based mixed-mode traffic light control.

    Supports passenger cars, buses, and trams.  Transit Signal Priority (TSP)
    is implemented as additional reward shaping terms that penalise holding
    public-transport vehicles at red lights beyond ``config.TSP_THRESHOLD``
    seconds.

    Parameters
    ----------
    sumo_home : Path
        Validated SUMO installation root.
    use_gui : bool
        Launch sumo-gui instead of headless sumo.
    port : int
        TraCI TCP port.
    step_length : float
        Simulation time per simulationStep() call (seconds).
    action_step : int
        Number of simulation steps between agent decisions.
    enable_tsp : bool
        If True (default) include TSP penalty terms in the reward signal.
        Set to False for ablation studies comparing plain vs TSP-aware agents.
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

        # Populated after reset()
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
    # Gym interface
    # ------------------------------------------------------------------

    def reset(self, *, seed: int | None = None) -> tuple[np.ndarray, dict]:
        """
        Start (or restart) the SUMO simulation and return the initial observation.

        Returns
        -------
        obs : np.ndarray
            Flat float32 observation vector.
        info : dict
            ``tls_ids``, ``tls_phases``, ``multimodal`` flag.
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
        Apply traffic-light actions and advance the simulation.

        Parameters
        ----------
        actions : dict[str, int]
            ``{tls_id: phase_index}`` for every controlled intersection.

        Returns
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
        """Disconnect TraCI and terminate the SUMO subprocess."""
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
        """Return aggregated episode metrics for the Database module."""
        return self._metrics.summarise()

    # ------------------------------------------------------------------
    # Observation  (multimodal: cars + PT separated)
    # ------------------------------------------------------------------

    def _get_observation(self) -> np.ndarray:
        """
        Build a flat, normalised observation vector for all controlled TLS.

        Layout per intersection (all values ∈ [0, 1])::

            [q_car_0…q_car_N,   queue lengths – cars only
             q_pt_0 …q_pt_N,    queue lengths – buses + trams
             w_car_0…w_car_N,   waiting time – cars only
             w_pt_0 …w_pt_N,    waiting time – buses + trams
             phase_oh_0…phase_oh_P]

        Separating car and PT queues lets the agent learn TSP behaviour:
        when the PT queue is non-zero and the car queue is low, granting
        a green phase to the PT lane yields a higher reward.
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

            # Normalise and pad to fixed length
            parts.extend([
                _pad(np.clip(q_car / MAX_QUEUE_LENGTH, 0, 1), MAX_LANES_PER_TLS),
                _pad(np.clip(q_pt  / MAX_QUEUE_LENGTH, 0, 1), MAX_LANES_PER_TLS),
                _pad(np.clip(w_car / MAX_WAITING_TIME, 0, 1), MAX_LANES_PER_TLS),
                _pad(np.clip(w_pt  / MAX_WAITING_TIME, 0, 1), MAX_LANES_PER_TLS),
            ])

            # One-hot phase encoding
            phase_oh = np.zeros(n_phases, dtype=np.float32)
            phase_oh[cur_phase] = 1.0
            parts.append(phase_oh)

        return np.concatenate(parts).astype(np.float32)

    def _obs_size(self) -> int:
        """Total length of the flat observation vector."""
        # 4 lane-feature groups (q_car, q_pt, w_car, w_pt) + one-hot phases
        per_tls = 4 * MAX_LANES_PER_TLS
        phases  = sum(self._tls_phases.values())
        return len(self._tls_ids) * per_tls + phases

    # ------------------------------------------------------------------
    # Reward  (with TSP shaping)
    # ------------------------------------------------------------------

    def _compute_reward(self) -> tuple[float, StepInfo]:
        """
        Compute the shaped reward including optional Transit Signal Priority.

        Base reward
        -----------
        r_base = w_wait × ΔW_all + w_queue × ΔQ_total + w_tp × T

        TSP penalty
        -----------
        For every public-transport vehicle whose accumulated waiting time
        exceeds TSP_THRESHOLD, an extra penalty is added proportional to the
        excess wait.  The penalty weight differs for buses and trams
        (trams are heavier: longer body, more passengers, harder to reroute).

        Returns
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
    # Traffic light control helpers
    # ------------------------------------------------------------------

    def _apply_yellow_transitions(self, actions: dict[str, int]) -> None:
        """
        Insert yellow phases where the agent switches to a different phase.

        The yellow state string is synthesised by replacing G/g with y in the
        current phase state, which prevents conflicting green phases from
        appearing simultaneously and avoids SUMO collision artefacts.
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
        """Set the chosen green phase on each controlled intersection."""
        for tls, phase in actions.items():
            self._traci.trafficlight.setPhase(tls, phase)

    # ------------------------------------------------------------------
    # SUMO process management
    # ------------------------------------------------------------------

    def _launch_sumo(self) -> None:
        """Start the SUMO binary as a background subprocess."""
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
    # Static helpers
    # ------------------------------------------------------------------

    @staticmethod
    def _import_traci():
        """Import the TraCI module or abort with a helpful message."""
        try:
            import traci  # type: ignore
            return traci
        except ImportError:
            print("[x] Cannot import 'traci'.")
            print("    Add SUMO tools to PYTHONPATH:")
            print("      export PYTHONPATH=$SUMO_HOME/tools:$PYTHONPATH")
            sys.exit(1)


# ---------------------------------------------------------------------------
# Utility
# ---------------------------------------------------------------------------

def _pad(arr: np.ndarray, length: int) -> np.ndarray:
    """Zero-pad or truncate *arr* to exactly *length* elements."""
    if len(arr) >= length:
        return arr[:length]
    return np.pad(arr, (0, length - len(arr)))
