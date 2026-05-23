"""
network_builder.py
==================
Построение дорожной сети для модуля окружения Калининграда.

Обязанности:
  - Вызывать инструмент SUMO ``netconvert`` для преобразования ``kaliningrad.osm``
    в файл сети SUMO (``kaliningrad.net.xml``).
  - Применять флаги, подходящие для российской городской сети:
      * Правостороннее движение (``--lefthand false``)
      * Определение и объединение сигналов светофоров
      * Объединение перекрёстков и обнаружение съездов
  - Записывать ошибки ``netconvert`` в специальный файл для удобной диагностики.
  - Пропускать конвертацию, если файл сети уже существует (идемпотентность).

Результирующий ``.net.xml`` используется как :mod:`demand_generator`
(проверка маршрутов), так и :mod:`simulation_runner` (через ``.sumocfg``).
"""

import sys
from pathlib import Path

from config import NET_FILE, OSM_FILE, OUTPUT_DIR
from sumo_utils import find_binary, run_subprocess


# ---------------------------------------------------------------------------
# Публичный API
# ---------------------------------------------------------------------------

def convert_osm_to_net(sumo_home: Path) -> None:
    """
    Преобразует загруженный OSM-файл в дорожную сеть SUMO.

    Вызывает ``netconvert`` с тщательно подобранным набором опций:

    * ``--geometry.remove`` – упрощение длинных прямых рёбер.
    * ``--roundabouts.guess`` – автоматическое обнаружение и маркировка круговых развязок.
    * ``--ramps.guess`` – вывод съездов/заездов на автомагистрали.
    * ``--junctions.join`` – слияние геометрически близких узлов перекрёстков.
    * ``--tls.guess-signals`` – вывод светофоров из тегов highway в OSM.
    * ``--tls.join`` – объединение смежных программ светофоров.
    * ``--keep-edges.by-vclass`` – сохранение только дорог, используемых транспортными средствами.

    Функция **идемпотентна**: если ``kaliningrad.net.xml`` уже существует,
    шаг конвертации пропускается.

    Параметры:
        sumo_home (Path): Проверенный корневой каталог установки SUMO (из
                          :func:`sumo_env.resolve_sumo_home`).

    Исключения:
        SystemExit: Если ``netconvert`` не найден или завершается с ошибкой.
    """
    if NET_FILE.exists():
        print(f"[↷] Файл сети уже существует ({NET_FILE}) – пропуск конвертации.")
        return

    if not OSM_FILE.exists():
        print(f"[✗] Исходный OSM-файл не найден: {OSM_FILE}")
        print("    Сначала выполните шаг загрузки (или удалите --skip-download).")
        sys.exit(1)

    netconvert = find_binary("netconvert", sumo_home)
    error_log  = OUTPUT_DIR / "netconvert_errors.log"

    cmd = [
        str(netconvert),
        "--osm-files", str(OSM_FILE),
        "--output-file", str(NET_FILE),
        # Направление движения – в России правостороннее
        "--lefthand", "false",
        # Фильтрация классов дорог
        "--keep-edges.by-vclass", "passenger,bus,bicycle,pedestrian,tram",
        # Очистка геометрии
        "--geometry.remove",
        "--roundabouts.guess",
        "--ramps.guess",
        # Объединение перекрёстков
        "--junctions.join",
        # Определение светофоров
        "--tls.guess-signals",
        "--tls.discard-simple",
        "--tls.join",
        # Логирование
        "--no-warnings", "true",
        "--error-log", str(error_log),
    ]

    print("[…] Преобразование OSM → сеть SUMO (может занять 1–3 минуты)…")
    run_subprocess(cmd, step_name="netconvert")
    print(f"[✓] Сеть записана → {NET_FILE}")
    print(f"    Журнал ошибок → {error_log}  (пуст = нет проблем)")