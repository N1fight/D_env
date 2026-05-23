"""
osm_downloader.py
=================
Загрузка данных OpenStreetMap для модуля окружения Калининграда.

Обязанности:
  - Формировать запрос Overpass QL для заданного ограничивающего прямоугольника.
  - Загружать сырой XML-файл OSM через Overpass API.
  - Сохранять результат в ``config.OSM_FILE``.
  - Пропускать загрузку, если файл уже существует (идемпотентность).

Загруженный ``.osm`` файл используется модулем :mod:`network_builder`.
"""

import sys
from pathlib import Path

from config import BBOX, OVERPASS_TIMEOUT, OVERPASS_URL, OSM_FILE


# ---------------------------------------------------------------------------
# Публичный API
# ---------------------------------------------------------------------------

def download_osm_data() -> None:
    """
    Загружает данные OpenStreetMap для Калининграда через Overpass API.

    Запрос Overpass QL извлекает *все* узлы, пути и отношения внутри
    ограничивающего прямоугольника, заданного в :mod:`config`. Для корректного
    восстановления топологии дорог ``netconvert`` требует полный набор данных.

    Функция **идемпотентна**: если ``kaliningrad.osm`` уже существует на диске,
    загрузка пропускается, что ускоряет повторные запуски при разработке.

    Исключения:
        SystemExit: Если пакет ``requests`` не установлен, или сетевой запрос
                    завершился неудачей после заданного тайм-аута.
    """
    _require_requests()

    if OSM_FILE.exists():
        print(f"[↷] Файл OSM уже существует ({OSM_FILE}) – пропуск загрузки.")
        return

    import requests  # импортируется после проверки доступности выше

    print("[…] Загрузка данных OSM для Калининграда через Overpass API…")
    print(
        f"    Ограничивающий прямоугольник  N={BBOX['north']}  S={BBOX['south']}  "
        f"E={BBOX['east']}  W={BBOX['west']}"
    )

    query = _build_overpass_query()

    try:
        response = requests.post(
            OVERPASS_URL,
            data={"data": query},
            timeout=OVERPASS_TIMEOUT,
            headers={"User-Agent": "KaliningradSUMOEnv/1.0 BachelorThesis"},
        )
        response.raise_for_status()
    except requests.exceptions.ConnectionError:
        print("[✗] Сетевая ошибка – не удаётся связаться с Overpass API.")
        print("    Проверьте интернет-соединение и повторите попытку.")
        sys.exit(1)
    except requests.exceptions.Timeout:
        print(f"[✗] Запрос превысил время ожидания ({OVERPASS_TIMEOUT}с).")
        print("    Возможно, Overpass API перегружен; попробуйте снова через несколько минут.")
        sys.exit(1)
    except requests.exceptions.HTTPError as exc:
        print(f"[✗] Ошибка HTTP от Overpass API: {exc}")
        sys.exit(1)

    OSM_FILE.write_bytes(response.content)
    size_kb = OSM_FILE.stat().st_size // 1024
    print(f"[✓] Данные OSM сохранены → {OSM_FILE}  ({size_kb} КБ)")


# ---------------------------------------------------------------------------
# Приватные вспомогательные функции
# ---------------------------------------------------------------------------

def _build_overpass_query() -> str:
    """
    Составляет строку запроса Overpass QL для заданного ограничивающего прямоугольника.

    Возвращает:
        str: Полный запрос Overpass QL, который получает узлы, пути и отношения,
             а затем рекурсивно разрешает все связанные элементы.
    """
    s, w, n, e = BBOX["south"], BBOX["west"], BBOX["north"], BBOX["east"]
    return (
        f"[out:xml][timeout:120];"
        f"("
        f"  node({s},{w},{n},{e});"
        f"  way({s},{w},{n},{e});"
        f"  relation({s},{w},{n},{e});"
        f");"
        f"out body;"
        f">;"
        f"out skel qt;"
    )


def _require_requests() -> None:
    """
    Проверяет, доступен ли пакет ``requests`` для импорта.

    Исключения:
        SystemExit: С подсказкой по установке, если ``requests`` отсутствует.
    """
    try:
        import requests  # noqa: F401
    except ImportError:
        print("[✗] Для загрузки OSM необходим пакет 'requests'.")
        print("    Установите его командой:  pip install requests")
        sys.exit(1)