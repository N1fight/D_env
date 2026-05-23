"""
sumo_utils.py
=============
Общие вспомогательные утилиты для модуля окружения SUMO (Калининград).

Переименован из ``utils.py``, чтобы избежать конфликта со сторонним пакетом
``utils``, который может присутствовать в активном виртуальном окружении.

Предоставляет:
  - ``run_subprocess``  – запуск внешнего процесса с унифицированной обработкой ошибок.
  - ``find_binary``     – поиск исполняемого файла SUMO в SUMO_HOME/bin или в PATH.

Эти функции импортируются всеми модулями, которые обращаются к инструментам SUMO
через командную строку, собирая логику обработки ошибок в одном месте.
"""

import shutil
import subprocess
import sys
from pathlib import Path


def find_binary(name: str, sumo_home: Path) -> Path:
    """
    Находит исполняемый файл SUMO в ``SUMO_HOME/bin`` или в системном PATH.

    Порядок поиска:
        1. ``<sumo_home>/bin/<name>[.exe]``  (предпочтительно – привязка к версии)
        2. Системный PATH через ``shutil.which``.

    Параметры:
        name (str):         Имя исполняемого файла *без* расширения (например, ``'netconvert'``).
        sumo_home (Path):   Проверенный каталог SUMO_HOME.

    Возвращает:
        Path: Абсолютный путь к найденному исполняемому файлу.

    Исключения:
        SystemExit: Если исполняемый файл не найден ни в одном из расположений.
    """
    ext = ".exe" if sys.platform == "win32" else ""
    candidate = sumo_home / "bin" / f"{name}{ext}"
    if candidate.exists():
        return candidate

    on_path = shutil.which(name)
    if on_path:
        return Path(on_path)

    print(f"[✗] Не удаётся найти исполняемый файл '{name}'.")
    print(f"    Искали в : {sumo_home / 'bin'}")
    print(f"    Системный PATH: не найден.")
    print(f"    Убедитесь, что SUMO установлен и его каталог 'bin' добавлен в PATH.")
    sys.exit(1)


def run_subprocess(cmd: list[str], step_name: str) -> None:
    """
    Выполняет *cmd* как подпроцесс с выводом в консоль в реальном времени.

    При ошибке выводятся последние 40 строк объединённого stdout/stderr для
    диагностики, затем процесс завершается с кодом возврата дочернего процесса.

    Параметры:
        cmd (list[str]):  Команда и её аргументы.
        step_name (str):  Человекочитаемая метка, используемая в сообщениях об ошибках.

    Исключения:
        SystemExit: Если исполняемый файл не найден или завершается с ненулевым кодом.
    """
    try:
        result = subprocess.run(
            cmd,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
        )
    except FileNotFoundError:
        print(f"[✗] Не удалось выполнить: {cmd[0]}")
        print( "    Убедитесь, что исполняемый файл существует и доступен для выполнения.")
        sys.exit(1)

    if result.returncode != 0:
        print(f"[✗] Шаг '{step_name}' завершился ошибкой (код выхода {result.returncode}).")
        print("─" * 60)
        lines = result.stdout.splitlines()
        for line in lines[-40:]:
            print("  ", line)
        print("─" * 60)
        sys.exit(result.returncode)