"""
main.py
=======
Точка входа командной строки для модуля окружения SUMO (Калининград).

Оркестрирует полный конвейер сборки (загрузка -> конвертация -> спрос ->
конфигурация) и затем либо запускает визуальный проверочный прогон, либо
безоконный базовый прогон.

Для RL обучения НЕ вызывайте этот скрипт.  Вместо этого импортируйте
``KaliningradTrafficEnv`` из ``traffic_env.py`` в вашем коде Агента::

    from traffic_env import KaliningradTrafficEnv
    from sumo_env import resolve_sumo_home

    env = KaliningradTrafficEnv(sumo_home=resolve_sumo_home())
    obs, info = env.reset()
    ...

Использование
-------------
    python main.py                            # сборка + открыть GUI
    python main.py --nogui                    # сборка + безоконный базовый прогон
    python main.py --vehicles 1000 --duration 7200
    python main.py --skip-download            # использовать существующий .osm файл
    python main.py --demo                     # запустить один эпизод с FixedTimeController
"""

import argparse
import sys
from pathlib import Path

from config import (
    CFG_FILE,
    DEFAULT_DURATION,
    DEFAULT_VEHICLES,
    NET_FILE,
    OSM_FILE,
    OUTPUT_DIR,
    ROUTES_FILE,
)
from demand_generator import generate_traffic_demand, write_sumo_config
from network_builder import convert_osm_to_net
from osm_downloader import download_osm_data
from simulation_runner import run_simulation
from sumo_env import resolve_sumo_home


# ---------------------------------------------------------------------------
# CLI (интерфейс командной строки)
# ---------------------------------------------------------------------------

def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        prog="main.py",
        description="Сборка и запуск симуляции дорожного движения Калининграда в SUMO.",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    parser.add_argument(
        "--nogui", action="store_true",
        help="Запуск без окна (headless). Создаёт tripinfo.xml/summary.xml как базовый уровень.",
    )
    parser.add_argument(
        "--vehicles", type=int, default=DEFAULT_VEHICLES, metavar="N",
        help="Количество генерируемых транспортных средств.",
    )
    parser.add_argument(
        "--duration", type=int, default=DEFAULT_DURATION, metavar="S",
        help="Продолжительность симуляции в секундах.",
    )
    parser.add_argument(
        "--skip-download", action="store_true",
        help=f"Пропустить загрузку OSM и повторно использовать существующий '{OSM_FILE}'.",
    )
    parser.add_argument(
        "--demo", action="store_true",
        help=(
            "После сборки запустить один полный эпизод с базовым FixedTimeController "
            "и вывести полученные метрики эпизода."
        ),
    )
    return parser.parse_args()


# ---------------------------------------------------------------------------
# Конвейер
# ---------------------------------------------------------------------------

def build_pipeline(args: argparse.Namespace, sumo_home: Path) -> None:
    """Запустить все шаги сборки (загрузка, конвертация, спрос, конфигурация)."""
    OUTPUT_DIR.mkdir(parents=True, exist_ok=True)

    if args.skip_download:
        if not OSM_FILE.exists():
            print(f"[x] Установлен --skip-download, но '{OSM_FILE}' не существует.")
            sys.exit(1)
        print(f"[>] Повторное использование существующего OSM файла: {OSM_FILE}")
    else:
        download_osm_data()

    convert_osm_to_net(sumo_home)
    generate_traffic_demand(sumo_home, n_vehicles=args.vehicles, duration=args.duration)
    write_sumo_config(duration=args.duration)

    print()
    print("[+] Файлы окружения готовы:")
    print(f"    OSM     -> {OSM_FILE}")
    print(f"    Сеть    -> {NET_FILE}")
    print(f"    Маршруты-> {ROUTES_FILE}")
    print(f"    Конфиг  -> {CFG_FILE}")
    print()


def run_demo(sumo_home: Path) -> None:
    """
    Запустить один полный эпизод с базовым FixedTimeController и вывести метрики.

    Это быстрая проверка работоспособности полного цикла RL от начала до конца
    перед передачей окружения компоненту Агента.
    """
    from baseline_controller import FixedTimeController
    from traffic_env import KaliningradTrafficEnv

    print("[>] Запуск демонстрационного эпизода с FixedTimeController…")
    env = KaliningradTrafficEnv(sumo_home=sumo_home, use_gui=False)
    controller = FixedTimeController(phase_duration=6)

    obs, info = env.reset()
    controller.reset()
    total_reward = 0.0
    step = 0

    while True:
        actions             = controller.select_actions(info)
        obs, reward, done, _, info = env.step(actions)
        total_reward += reward
        step += 1
        if done:
            break

    metrics = env.collect_episode_metrics()
    metrics_path = metrics.save()
    env.close()

    print(f"\n[+] Демонстрационный эпизод завершён ({step} шагов принятия решений).")
    print(f"    Общая награда       : {total_reward:.2f}")
    print(f"    Прибыло ТС          : {metrics.vehicles_arrived}")
    print(f"    Среднее время ожидания: {metrics.mean_waiting_time:.1f} с")
    print(f"    Средняя длина очереди: {metrics.mean_queue_length:.1f} ТС")
    print(f"    Метрики сохранены в : {metrics_path}")


# ---------------------------------------------------------------------------
# Точка входа
# ---------------------------------------------------------------------------

def main() -> None:
    _print_banner()
    args      = parse_args()
    sumo_home = resolve_sumo_home()

    build_pipeline(args, sumo_home)

    if args.demo:
        run_demo(sumo_home)
    else:
        run_simulation(sumo_home, use_gui=not args.nogui)


def _print_banner() -> None:
    w = 64
    print("=" * w)
    print("  Симуляция дорожного движения Калининграда – Модуль окружения")
    print("  RL-управление светофорами  |  Бакалаврская работа")
    print("=" * w)


if __name__ == "__main__":
    main()