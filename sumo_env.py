"""
sumo_env.py
===========
Обнаружение установки SUMO для модуля окружения Калининграда.

Обязанности:
  - Проверить переменную окружения SUMO_HOME, если она уже задана.
  - Автоматически обнаружить SUMO в списке распространённых путей установки.
  - Вывести практические инструкции по установке и прервать выполнение, если SUMO не найден.

Этот модуль всегда вызывается *первым* в ``main.py``, чтобы все последующие
модули могли рассчитывать на доступный корректный ``sumo_home: Path``.
"""

import os
import sys
import textwrap
from pathlib import Path

from config import SUMO_SEARCH_PATHS


# ---------------------------------------------------------------------------
# Публичный API
# ---------------------------------------------------------------------------

def resolve_sumo_home() -> Path:
    """
    Возвращает проверенный путь к корневому каталогу установки SUMO (SUMO_HOME).

    Порядок определения:
        1. Переменная окружения ``SUMO_HOME``, если она задана и корректна.
        2. Автоопределение по путям из :data:`config.SUMO_SEARCH_PATHS`.

    Побочный эффект:
        Устанавливает ``os.environ["SUMO_HOME"]`` при автоопределении, чтобы
        собственные инструменты SUMO на Python (``randomTrips.py`` и др.)
        могли найти свои компоненты.

    Возвращает:
        Path: Проверенный каталог установки SUMO.

    Исключения:
        SystemExit: С пошаговыми инструкциями по установке, если SUMO
                    не удалось найти.
    """
    # 1. Переменная окружения
    env_val = os.environ.get("SUMO_HOME")
    if env_val:
        candidate = Path(env_val)
        if _is_valid(candidate):
            print(f"[✓] SUMO_HOME (переменная окружения): {candidate}")
            return candidate
        print(
            f"[!] SUMO_HOME указывает на '{candidate}', но этот каталог не содержит "
            f"подкаталога 'tools' – возможно, это некорректный корень SUMO."
        )

    # 2. Автоопределение
    print("[…] Поиск SUMO в стандартных путях установки…")
    for path_str in SUMO_SEARCH_PATHS:
        candidate = Path(path_str)
        if _is_valid(candidate):
            print(f"[✓] SUMO автоматически найден: {candidate}")
            os.environ["SUMO_HOME"] = str(candidate)
            return candidate

    # 3. Неудача с подсказкой
    _print_install_guide()
    sys.exit(1)


# ---------------------------------------------------------------------------
# Приватные вспомогательные функции
# ---------------------------------------------------------------------------

def _is_valid(path: Path) -> bool:
    """Возвращает True, если *path* похож на настоящий корень установки SUMO."""
    return path.is_dir() and (path / "tools").is_dir()


def _print_install_guide() -> None:
    """Выводит платформенно-зависимые инструкции по установке SUMO."""
    guide = """
    ╔══════════════════════════════════════════════════════════════╗
    ║              Не удалось найти установку SUMO                 ║
    ╠══════════════════════════════════════════════════════════════╣
    ║  Установите Eclipse SUMO и задайте переменную SUMO_HOME.    ║
    ║                                                              ║
    ║  Windows                                                     ║
    ║    1. Загрузите: https://sumo.dlr.de/docs/Downloads.php      ║
    ║    2. Запустите установщик (добавляет SUMO_HOME автомат.).   ║
    ║    3. Или задайте вручную:                                   ║
    ║       setx SUMO_HOME "C:\\Program Files (x86)\\Eclipse\\SUMO" ║
    ║                                                              ║
    ║  Linux (Ubuntu / Debian)                                     ║
    ║    sudo apt install sumo sumo-tools                          ║
    ║    export SUMO_HOME=/usr/share/sumo                          ║
    ║    # добавьте export в ~/.bashrc для сохранения              ║
    ║                                                              ║
    ║  macOS (Homebrew)                                            ║
    ║    brew install sumo                                         ║
    ║    export SUMO_HOME=/opt/homebrew/opt/sumo/share/sumo        ║
    ╚══════════════════════════════════════════════════════════════╝
    """
    print(textwrap.dedent(guide))