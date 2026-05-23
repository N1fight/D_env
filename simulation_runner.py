"""
simulation_runner.py
====================
Запускатель симуляции на этапе сборки для модуля окружения Калининграда.

Этот модуль используется ``main.py`` для выполнения однократного
визуального или безоконного прогона уже собранной симуляции (полезно для
проверки карты и транспортного спроса перед началом RL-обучения).

Для RL-обучения компонент Агента должен напрямую использовать
``KaliningradTrafficEnv`` из ``traffic_env.py``, который управляет
собственным подпроцессом SUMO.
"""

import subprocess
import sys
from pathlib import Path

from config import CFG_FILE, TRACI_PORT
from sumo_utils import find_binary, run_subprocess


def run_simulation(sumo_home: Path, *, use_gui: bool = True) -> None:
    """
    Запускает отдельный прогон симуляции SUMO.

    Режим с GUI
        Открывает ``sumo-gui`` в интерактивном режиме. Блокирует выполнение,
        пока пользователь не закроет окно. Идеально для визуального осмотра
        дорожной сети Калининграда и сгенерированных потоков транспортных
        средств перед началом RL-обучения.

    Безоконный режим
        Запускает ``sumo`` до завершения без окна. Создаёт ``tripinfo.xml`` и
        ``summary.xml`` как базовый прогон с фиксированными фазами (без агента,
        все стандартные настройки сигналов).

    Параметры
    ----------
    sumo_home : Path
        Проверенный корневой каталог установки SUMO.
    use_gui : bool
        ``True`` -> ``sumo-gui``;  ``False`` -> ``sumo``.
    """
    binary_name = "sumo-gui" if use_gui else "sumo"
    binary = find_binary(binary_name, sumo_home)
    cmd    = [str(binary), "-c", str(CFG_FILE)]

    if use_gui:
        print("\n[>] Запуск SUMO GUI…")
        print("    Нажмите кнопку воспроизведения на панели инструментов для старта.")
        print(f"   Подключите Агента через TraCI на порту {TRACI_PORT}.\n")
        subprocess.run(cmd, check=False)
    else:
        print("\n[>] Выполнение безоконной базовой симуляции…")
        run_subprocess(cmd, step_name="sumo (headless)")
        print("[+] Готово. Проверьте kaliningrad_sim/tripinfo.xml и summary.xml.")