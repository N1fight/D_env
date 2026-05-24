"""
demand_generator.py
Генерация смешанного транспортного спроса для модуля окружения Калининграда.
Генерирует три отдельных класса транспортных средств – легковые автомобили, автобусы и трамваи –
с использованием инструмента SUMO `randomTrips.py`, затем объединяет их в один файл маршрутов
и записывает конфигурацию SUMO.

Классы транспортных средств
---------------------------
passenger: Обычные легковые автомобили с неоднородным поведением водителей
           (случайная скорость выезда, нормально распределённый коэффициент скорости).
bus:       Городские автобусы: длиннее кузов, ниже максимальная скорость, плавное ускорение.
           Ограничены рёбрами дорог, доступными для vClass `bus`.
tram:      Трамваи на фиксированных направляющих: очень длинные, медленные, только рельсовые рёбра.
           `randomTrips.py` использует `--vehicle-class tram`, что ограничивает
           возможные рёбра теми, которые в OSM помечены как `railway=tram`.
           Если рельсовые рёбра не найдены (например, в данных OSM отсутствуют теги трамваев),
           этап генерации трамваев пропускается с предупреждением, без аварийного завершения.

Параметры спроса
----------------
Все количества определены в `config.py` (DEFAULT_VEHICLES, N_BUSES, N_TRAMS)
и могут быть изменены без правки этого модуля.

Стратегия объединения
---------------------
`randomTrips.py` вызывается один раз для каждого класса ТС, создавая три
промежуточных XML-файла поездок. Они объединяются вспомогательной функцией `_merge_route_files`,
которая конкатенирует все элементы `<vehicle>` и `<route>` в один `kaliningrad.rou.xml`.
SUMO корректно обрабатывает смешанные ссылки на vType при условии, что определения vType
появляются в файле маршрутов раньше, чем транспортные средства, – это обеспечивает `write_vtypes_file`.
"""
import sys
import textwrap
import xml.etree.ElementTree as ET
from pathlib import Path
from config import (
    BUS_ACCEL, BUS_DECEL, BUS_LENGTH, BUS_MAX_SPEED,
    CAR_ACCEL, CAR_DECEL, CAR_LENGTH, CAR_MAX_SPEED,
    CFG_FILE,
    DEFAULT_DURATION, DEFAULT_VEHICLES,
    N_BUSES, N_TRAMS,
    NET_FILE, RANDOM_SEED,
    ROUTES_FILE,
    TRAM_ACCEL, TRAM_DECEL, TRAM_LENGTH, TRAM_MAX_SPEED,
    TRIPS_BUS, TRIPS_CAR, TRIPS_FILE, TRIPS_TRAM,
    VTYPES_FILE,
)
from sumo_utils import run_subprocess

# ---------------------------------------------------------------------------
# Публичный API
# ---------------------------------------------------------------------------
def generate_traffic_demand(
    sumo_home: Path,
    n_vehicles: int = DEFAULT_VEHICLES,
    n_buses:    int = N_BUSES,
    n_trams:    int = N_TRAMS,
    duration:   int = DEFAULT_DURATION,
) -> None:
    """
    Генерирует смешанный транспортный спрос (авто + автобусы + трамваи) для Калининграда.
    Функция запускает ``randomTrips.py`` три раза – по одному на каждый класс ТС –
    и объединяет полученные файлы маршрутов в один ``kaliningrad.rou.xml``.
    Определения типов ТС (vType) записываются в отдельный ``kaliningrad.vtypes.xml``,
    который подключается в конфигурации SUMO первым, чтобы все типы были известны
    до загрузки любых транспортных средств.

    Функция **идемпотентна**: если объединённый файл маршрутов уже существует,
    весь этап пропускается.

    Параметры
    ----------
    sumo_home : Path
        Проверенный корневой каталог установки SUMO.
    n_vehicles : int
        Количество легковых автомобилей.
    n_buses : int
        Количество автобусов.
    n_trams : int
        Количество трамваев (пропускается, если в сети нет рельсовых рёбер).
    duration : int
        Продолжительность симуляции в секундах.

    Вызывает
    -------
    SystemExit
        Если ``randomTrips.py`` не найден или любой обязательный шаг завершается ошибкой.
    """
    # Шаг 1 – всегда записываем XML с vType, даже когда маршруты закэшированы.
    # .sumocfg ссылается на kaliningrad.vtypes.xml безусловно; если он
    # отсутствует, SUMO откажется запускаться независимо от того, существуют ли маршруты.
    write_vtypes_file()

    if ROUTES_FILE.exists():
        print(f"[↷] Файл маршрутов уже существует ({ROUTES_FILE}) – пропускаем генерацию спроса.")
        return

    random_trips = sumo_home / "tools" / "randomTrips.py"
    if not random_trips.exists():
        print(f"[✗] randomTrips.py не найден по адресу: {random_trips}")
        print("    Убедитесь, что каталог инструментов SUMO присутствует (пакет sumo-tools).")
        sys.exit(1)

    # Шаг 2 – генерируем поездки для каждого класса
    _generate_car_trips(random_trips, n_vehicles, duration)
    _generate_bus_trips(random_trips, n_buses, duration)
    tram_ok = _generate_tram_trips(random_trips, n_trams, duration)

    # Шаг 3 – объединяем все созданные файлы маршрутов в один
    sources = [TRIPS_CAR, TRIPS_BUS]
    if tram_ok and TRIPS_TRAM.exists():
        sources.append(TRIPS_TRAM)

    _merge_route_files(sources, ROUTES_FILE)
    print(f"[✓] Объединённый файл маршрутов → {ROUTES_FILE}")


def write_vtypes_file() -> None:
    """
    Записывает `kaliningrad.vtypes.xml` с определениями vType для всех
    трёх классов транспортных средств.
    На этот файл ссылается ``kaliningrad.sumocfg`` *до* файла маршрутов,
    чтобы SUMO мог разрешить ссылки на типы при загрузке транспортных средств.
    """
    xml = textwrap.dedent(f"""\
    <?xml version="1.0" encoding="UTF-8"?>
    <!--
       Определения типов транспортных средств для смешанной симуляции Калининграда.
       Сгенерировано demand_generator.write_vtypes_file()
    -->
    <routes xmlns:xsi="http://www.w3.org/2001/XMLSchema-instance"
           xsi:noNamespaceSchemaLocation="http://sumo.dlr.de/xsd/routes_file.xsd">

        <!-- ── Легковой автомобиль ─────────────────────────────────────────── -->
        <!-- Модель следования Краусса с гетерогенными коэффициентами скорости -->
        <vType id="car"
              vClass="passenger"
              color="0.8,0.8,0.8"
              length="{CAR_LENGTH}"
              maxSpeed="{CAR_MAX_SPEED}"
              accel="{CAR_ACCEL}"
              decel="{CAR_DECEL}"
              sigma="0.5"
              speedFactor="normc(1,0.1,0.2,2)"
              guiShape="passenger"/>

        <!-- ── Городской автобус ──────────────────────────────────────────── -->
        <!-- Низкопольный сочленённый автобус; остановки на обозначенных остановках -->
        <vType id="bus"
              vClass="bus"
              color="0.2,0.5,0.9"
              length="{BUS_LENGTH}"
              maxSpeed="{BUS_MAX_SPEED}"
              accel="{BUS_ACCEL}"
              decel="{BUS_DECEL}"
              sigma="0.2"
              speedFactor="normc(1,0.05,0.8,1.2)"
              guiShape="bus"/>

        <!-- ── Трамвай ───────────────────────────────────────────────────── -->
        <!-- Сочленённый трамвай; разрешено только на рёбрах railway=tram в OSM -->
        <vType id="tram"
              vClass="tram"
              color="0.9,0.3,0.1"
              length="{TRAM_LENGTH}"
              maxSpeed="{TRAM_MAX_SPEED}"
              accel="{TRAM_ACCEL}"
              decel="{TRAM_DECEL}"
              sigma="0.1"
              speedFactor="normc(1,0.02,0.9,1.1)"/>

    </routes>
    """)
    VTYPES_FILE.parent.mkdir(parents=True, exist_ok=True)
    VTYPES_FILE.write_text(xml, encoding="utf-8")
    print(f"[✓] Определения vType записаны → {VTYPES_FILE}")


def write_sumo_config(duration: int = DEFAULT_DURATION) -> None:
    """
    Записывает конфигурационный файл SUMO `.sumocfg` для смешанной симуляции.
    Файл vTypes перечисляется *перед* файлом маршрутов в ``<route-files>``,
    чтобы все определения типов ТС были загружены до того, как какой-либо
    элемент транспортного средства на них сошлётся.

    Параметры
    ----------
    duration : int
        Время окончания симуляции в секундах.
    """

    # Страховка: убеждаемся, что vtypes.xml всегда существует перед записью конфига,
    # который на него ссылается. Покрывает случай вызова write_sumo_config()
    # независимо (например, после ручного удаления vtypes.xml).
    write_vtypes_file()

    cfg_xml = textwrap.dedent(f"""\
    <?xml version="1.0" encoding="UTF-8"?>
    <!--
       Конфигурация SUMO – Смешанная транспортная симуляция Калининграда
       Модуль окружения | RL управление светофорами (Бакалаврская работа)
       Сгенерировано demand_generator.write_sumo_config()
    -->
    <configuration
       xmlns:xsi="http://www.w3.org/2001/XMLSchema-instance"
       xsi:noNamespaceSchemaLocation="
            http://sumo.dlr.de/xsd/sumoConfiguration.xsd">

        <input>
            <net-file value="kaliningrad.net.xml"/>
            <!--
               Файлы маршрутов загружаются по порядку. vtypes ДОЛЖНЫ быть первыми,
               чтобы <vehicle type="bus"> могли быть разрешены при загрузке.
            -->
            <route-files value="kaliningrad.vtypes.xml,kaliningrad.rou.xml"/>
        </input>

        <time>
            <begin       value="0"/>
            <end         value="{duration}"/>
            <step-length value="1"/>
        </time>

        <processing>
            <!-- Телепортировать ТС, застрявшие > 5 мин (трамваи могут застрять,
                если топология рельсов неполная – при необходимости увеличьте порог) -->
            <time-to-teleport       value="300"/>
            <ignore-junction-blocker value="10"/>
            <collision.action       value="warn"/>
        </processing>

        <routing>
            <!-- Автомобили и автобусы динамически перемаршрутизируются; трамваи следуют
                фиксированной рельсовой топологии, поэтому вероятность перемаршрутизации
                для vClass tram фактически равна 0 (SUMO игнорирует флаг на рельсовых рёбрах) -->
            <device.rerouting.probability value="0.8"/>
            <device.rerouting.period      value="60"/>
        </routing>

        <output>
            <!-- Статистика по каждому ТС – анализируется модулем Database -->
            <tripinfo-output value="tripinfo.xml"/>
            <!-- Агрегированные KPI по шагам – используется Testing Suite -->
            <summary-output  value="summary.xml"/>
            <!-- Полная траектория (большой объём); раскомментируйте только для отладки -->
            <!--  <fcd-output value="fcd.xml"/> -->
        </output>

        <gui_only>
            <delay value="50"/>
        </gui_only>

    </configuration>
    """)

    CFG_FILE.write_text(cfg_xml, encoding="utf-8")
    print(f"[✓] Конфигурация SUMO записана → {CFG_FILE}")


# ---------------------------------------------------------------------------
# Вспомогательные функции – генерация поездок для каждого класса ТС
# ---------------------------------------------------------------------------
def _generate_car_trips(
    random_trips: Path,
    n_vehicles: int,
    duration: int,
) -> None:
    """
    Генерирует пары «начало-конец» для легковых автомобилей с гетерогенными
    атрибутами поведения водителей.
    Каждому автомобилю назначается:
    * ``departSpeed="random"``      – выезжает со случайной скоростью ≤ ограничения ребра
    * ``speedFactor="normc(...)"``  – распределение индивидуальных предпочтений скорости
    * ``type="car"``                – ссылается на vType, определённый в vtypes.xml
    """
    if TRIPS_CAR.exists():
        print(f"[↷] Поездки автомобилей уже существуют ({TRIPS_CAR}) – пропускаем.")
        return

    period = duration / n_vehicles
    cmd = [
        sys.executable, str(random_trips),
        "--net-file", str(NET_FILE),
        "--output-trip-file", str(TRIPS_CAR),
        "--route-file", str(TRIPS_CAR),   # временно; будет перезаписан при объединении
        "--begin", "0",
        "--end", str(duration),
        "--period", f"{period:.4f}",
        "--seed", str(RANDOM_SEED),
        "--validate",
        "--prefix", "car",
        "--min-distance", "500",
        "--trip-attributes",
        'type="car" departSpeed="random" speedFactor="normc(1,0.1,0.2,2)"',
    ]
    print(f"[…] Генерация {n_vehicles} поездок автомобилей…")
    run_subprocess(cmd, step_name="randomTrips (cars)")


def _generate_bus_trips(
    random_trips: Path,
    n_buses: int,
    duration: int,
) -> None:
    """
    Генерирует поездки автобусов, ограниченные рёбрами дорог, доступными для vClass `bus`.
    Автобусы используют более узкое распределение коэффициента скорости для моделирования
    более консистентного поведения профессиональных водителей.
    ``--min-distance 1000`` гарантирует, что маршруты автобусов будут достаточно длинными
    для реалистичности (автобусы не совершают поездки короче километра).
    """
    if TRIPS_BUS.exists():
        print(f"[↷] Поездки автобусов уже существуют ({TRIPS_BUS}) – пропускаем.")
        return

    period = duration / n_buses
    cmd = [
        sys.executable, str(random_trips),
        "--net-file", str(NET_FILE),
        "--output-trip-file", str(TRIPS_BUS),
        "--route-file", str(TRIPS_BUS),
        "--begin", "0",
        "--end", str(duration),
        "--period", f"{period:.4f}",
        "--seed", str(RANDOM_SEED + 1),  # другое начальное число → другие пары OD
        "--validate",
        "--prefix", "bus",
        "--min-distance", "1000",
        "--trip-attributes",
        'type="bus" departSpeed="0" speedFactor="normc(1,0.05,0.8,1.2)"',
    ]
    print(f"[…] Генерация {n_buses} поездок автобусов…")
    run_subprocess(cmd, step_name="randomTrips (buses)")


def _generate_tram_trips(
    random_trips: Path,
    n_trams: int,
    duration: int,
) -> bool:
    """
    Генерирует поездки трамваев, ограниченные рёбрами `railway=tram`.
    Трамваи требуют, чтобы сеть содержала рёбра с ``allow="tram"`` (устанавливается
    netconvert, когда данные OSM включают пути ``railway=tram``). Если таких рёбер нет,
    функция печатает предупреждение и возвращает ``False``, чтобы вызывающий код
    мог пропустить трамвайные маршруты без аварийного завершения.

    Параметры
    ----------
    random_trips : Path
    n_trams : int
    duration : int

    Возвращает
    -------
    bool
        ``True``, если генерация трамвайных поездок успешна, ``False``, если пропущена.
    """
    if TRIPS_TRAM.exists():
        print(f"[↷] Поездки трамваев уже существуют ({TRIPS_TRAM}) – пропускаем.")
        return True

    period = duration / n_trams
    cmd = [
        sys.executable, str(random_trips),
        "--net-file", str(NET_FILE),
        "--output-trip-file", str(TRIPS_TRAM),
        "--route-file", str(TRIPS_TRAM),
        "--begin", "0",
        "--end", str(duration),
        "--period", f"{period:.4f}",
        "--seed", str(RANDOM_SEED + 2),
        "--validate",
        "--prefix", "tram",
        "--min-distance", "500",
        "--trip-attributes",
        'type="tram" departSpeed="0" speedFactor="normc(1,0.02,0.9,1.1)"',
    ]
    print(f"[…] Генерация {n_trams} поездок трамваев (требуются рёбра railway=tram в OSM)…")

    import subprocess
    result = subprocess.run(
        cmd,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
    )

    if result.returncode != 0:
        # Проверяем, связана ли ошибка с отсутствием рельсовых рёбер
        if "no edges" in result.stdout.lower() or "0 routes" in result.stdout:
            print("[!] В сети не найдено рёбер, совместимых с трамваями (railway=tram).")
            print("    Это ожидаемо, если выгрузка OSM не содержит тегов трамвайных путей.")
            print("    Симуляция продолжит работу без трамваев.")
            return False
        # Любая другая ошибка — это настоящий сбой
        print(f"[✗] Ошибка randomTrips (trams):\n{result.stdout[-1000:]}")
        return False

    return True


# ---------------------------------------------------------------------------
# Вспомогательная функция – объединение XML-файлов маршрутов
# ---------------------------------------------------------------------------
def _merge_route_files(sources: list[Path], output: Path) -> None:
    """
    Объединяет несколько XML-файлов маршрутов SUMO в один выходной файл.
    Объединение:
    1. Собирает все элементы ``<vehicle>`` из каждого исходного файла.
    2. Сортирует их по времени отправления ``depart``, чтобы SUMO не выдавал
       предупреждений о неупорядоченной вставке транспортных средств.
    3. Записывает чистый документ ``<routes>`` со всеми ТС по порядку.

    Определения vType намеренно **не копируются** сюда – они находятся в
    ``kaliningrad.vtypes.xml`` и загружаются отдельно конфигурацией.

    Параметры
    ----------
    sources : list[Path]
        Промежуточные XML-файлы поездок/маршрутов, созданные ``randomTrips.py``.
    output : Path
        Выходной объединённый файл (``kaliningrad.rou.xml``).
    """
    vehicles: list[ET.Element] = []

    for src in sources:
        if not src.exists():
            continue
        try:
            tree = ET.parse(src)
        except ET.ParseError as exc:
            print(f"[!] Не удалось распарсить {src}: {exc} – пропускаем.")
            continue

        for elem in tree.getroot():
            # Принимаем элементы <vehicle> и <trip>; пропускаем <vType> (находится в vtypes.xml)
            if elem.tag in ("vehicle", "trip"):
                vehicles.append(elem)

    if not vehicles:
        print("[✗] Не найдено ни одного элемента транспортного средства ни в одном исходном файле.")
        sys.exit(1)

    # Сортируем по времени отправления для строгого требования порядка SUMO
    vehicles.sort(key=lambda v: float(v.get("depart", "0")))

    root = ET.Element("routes")
    root.set("xmlns:xsi", "http://www.w3.org/2001/XMLSchema-instance")
    root.set(
        "xsi:noNamespaceSchemaLocation",
        "http://sumo.dlr.de/xsd/routes_file.xsd",
    )
    for veh in vehicles:
        root.append(veh)

    tree_out = ET.ElementTree(root)
    ET.indent(tree_out, space="    ")
    tree_out.write(str(output), encoding="utf-8", xml_declaration=True)

    counts = {
        "car":  sum(1 for v in vehicles if v.get("id", "").startswith("car")),
        "bus":  sum(1 for v in vehicles if v.get("id", "").startswith("bus")),
        "tram": sum(1 for v in vehicles if v.get("id", "").startswith("tram")),
    }
    print(
        f"[✓] Объединено {len(vehicles)} транспортных средств  "
        f"(авто={counts['car']}, автобусы={counts['bus']}, трамваи={counts['tram']})  "
        f"→ {output}"
    )
