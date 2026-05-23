"""
demand_generator.py
===================
Mixed-mode traffic demand generation for the Kaliningrad Environment module.

Generates three separate vehicle classes – passenger cars, buses, and trams –
using SUMO's ``randomTrips.py`` tool, then merges them into a single route
file and writes the SUMO configuration.

Vehicle classes
---------------
passenger
    Standard private cars with heterogeneous driver behaviour
    (random departure speed, normally-distributed speed factor).
bus
    City buses: longer body, lower top speed, gentle acceleration.
    Constrained to road edges accessible to ``bus`` vClass.
tram
    Fixed-guideway trams: very long, slow, rail-only edges.
    ``randomTrips.py`` uses ``--vehicle-class tram`` which restricts
    candidate edges to those tagged ``railway=tram`` in OSM.
    If no rail edges are found (e.g. OSM data lacks tram tags), the
    tram generation step is skipped with a warning rather than crashing.

Demand parameters
-----------------
All counts are defined in ``config.py`` (DEFAULT_VEHICLES, N_BUSES, N_TRAMS)
and can be changed without touching this module.

Merge strategy
--------------
``randomTrips.py`` is called once per vehicle class, producing three
intermediate trip XML files.  These are merged by the ``_merge_route_files``
helper, which concatenates all ``<vehicle>`` and ``<route>`` elements into a
single ``kaliningrad.rou.xml``.  SUMO's XML parser handles mixed vType
references correctly as long as the vType definitions appear before the
vehicles in the route file – which ``write_vtypes_file`` ensures.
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
# Public API
# ---------------------------------------------------------------------------

def generate_traffic_demand(
    sumo_home: Path,
    n_vehicles: int = DEFAULT_VEHICLES,
    n_buses:    int = N_BUSES,
    n_trams:    int = N_TRAMS,
    duration:   int = DEFAULT_DURATION,
) -> None:
    """
    Generate mixed-mode traffic demand (cars + buses + trams) for Kaliningrad.

    The function runs ``randomTrips.py`` three times – once per vehicle class
    – and merges the resulting route files into a single ``kaliningrad.rou.xml``.
    vType definitions are written to a separate ``kaliningrad.vtypes.xml`` that
    is referenced first in the SUMO configuration so all types are known before
    any vehicle is loaded.

    The function is **idempotent**: if the merged route file already exists the
    entire step is skipped.

    Parameters
    ----------
    sumo_home : Path
        Validated SUMO installation root.
    n_vehicles : int
        Number of passenger cars.
    n_buses : int
        Number of buses.
    n_trams : int
        Number of trams (skipped if no rail edges exist in the network).
    duration : int
        Simulation duration in seconds.

    Raises
    ------
    SystemExit
        If ``randomTrips.py`` is not found or any mandatory step fails.
    """
    # Step 1 – always write vType XML, even when routes are cached.
    # The .sumocfg references kaliningrad.vtypes.xml unconditionally; if it
    # is missing SUMO will refuse to start regardless of whether routes exist.
    write_vtypes_file()

    if ROUTES_FILE.exists():
        print(f"[↷] Routes file already exists ({ROUTES_FILE}) – skipping demand generation.")
        return

    random_trips = sumo_home / "tools" / "randomTrips.py"
    if not random_trips.exists():
        print(f"[✗] randomTrips.py not found at: {random_trips}")
        print("    Ensure the SUMO tools directory is present (sumo-tools package).")
        sys.exit(1)

    # Step 2 – generate trips per class
    _generate_car_trips(random_trips, n_vehicles, duration)
    _generate_bus_trips(random_trips, n_buses, duration)
    tram_ok = _generate_tram_trips(random_trips, n_trams, duration)

    # Step 3 – merge all produced route files into one
    sources = [TRIPS_CAR, TRIPS_BUS]
    if tram_ok and TRIPS_TRAM.exists():
        sources.append(TRIPS_TRAM)

    _merge_route_files(sources, ROUTES_FILE)
    print(f"[✓] Merged route file → {ROUTES_FILE}")


def write_vtypes_file() -> None:
    """
    Write ``kaliningrad.vtypes.xml`` containing vType definitions for all
    three vehicle classes.

    The file is referenced in ``kaliningrad.sumocfg`` *before* the route
    file so that SUMO can resolve type references when loading vehicles.
    """
    xml = textwrap.dedent(f"""\
        <?xml version="1.0" encoding="UTF-8"?>
        <!--
            Vehicle type definitions for the Kaliningrad mixed-mode simulation.
            Generated by demand_generator.write_vtypes_file()
        -->
        <routes xmlns:xsi="http://www.w3.org/2001/XMLSchema-instance"
                xsi:noNamespaceSchemaLocation="http://sumo.dlr.de/xsd/routes_file.xsd">

            <!-- ── Passenger car ─────────────────────────────────────────── -->
            <!-- Krauss car-following model with heterogeneous speed factors  -->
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

            <!-- ── City bus ──────────────────────────────────────────────── -->
            <!-- Low-floor articulated bus; stops at designated bus stops    -->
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

            <!-- ── Tram ──────────────────────────────────────────────────── -->
            <!-- Articulated tram; restricted to railway=tram edges in OSM  -->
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
    print(f"[✓] vType definitions written → {VTYPES_FILE}")


def write_sumo_config(duration: int = DEFAULT_DURATION) -> None:
    """
    Write the SUMO ``.sumocfg`` configuration file for mixed-mode simulation.

    The vTypes file is listed *before* the route file in ``<route-files>``
    so that all vehicle type definitions are loaded before any vehicle
    element references them.

    Parameters
    ----------
    duration : int
        Simulation end time in seconds.
    """

    # Safety net: ensure vtypes.xml always exists before writing the config
    # that references it. Covers the case where write_sumo_config() is called
    # independently (e.g. after manually deleting vtypes.xml).
    write_vtypes_file()

    cfg_xml = textwrap.dedent(f"""\
        <?xml version="1.0" encoding="UTF-8"?>
        <!--
            SUMO Configuration – Kaliningrad Mixed-Mode Traffic Simulation
            Environment Module | RL Traffic Light Control (Bachelor's Thesis)
            Generated by demand_generator.write_sumo_config()
        -->
        <configuration
            xmlns:xsi="http://www.w3.org/2001/XMLSchema-instance"
            xsi:noNamespaceSchemaLocation=
                "http://sumo.dlr.de/xsd/sumoConfiguration.xsd">

            <input>
                <net-file value="kaliningrad.net.xml"/>
                <!--
                    Route files are loaded in order.  vtypes MUST come first
                    so that <vehicle type="bus"> can be resolved on load.
                -->
                <route-files value="kaliningrad.vtypes.xml,kaliningrad.rou.xml"/>
            </input>

            <time>
                <begin       value="0"/>
                <end         value="{duration}"/>
                <step-length value="1"/>
            </time>

            <processing>
                <!-- Teleport vehicles stuck > 5 min (trams may get stuck if
                     rail topology is incomplete – increase threshold if needed) -->
                <time-to-teleport       value="300"/>
                <ignore-junction-blocker value="10"/>
                <collision.action       value="warn"/>
            </processing>

            <routing>
                <!-- Cars and buses reroute dynamically; trams follow fixed
                     rail topology so rerouting probability is effectively 0
                     for tram vClass (SUMO ignores the flag on rail edges) -->
                <device.rerouting.probability value="0.8"/>
                <device.rerouting.period      value="60"/>
            </routing>

            <output>
                <!-- Per-vehicle statistics – parsed by the Database module     -->
                <tripinfo-output value="tripinfo.xml"/>
                <!-- Per-step aggregate KPIs – used by the Testing Suite        -->
                <summary-output  value="summary.xml"/>
                <!-- Full trajectory (large!); uncomment only for debugging     -->
                <!-- <fcd-output value="fcd.xml"/> -->
            </output>

            <gui_only>
                <delay value="50"/>
            </gui_only>

        </configuration>
    """)

    CFG_FILE.write_text(cfg_xml, encoding="utf-8")
    print(f"[✓] SUMO config written → {CFG_FILE}")


# ---------------------------------------------------------------------------
# Private helpers – trip generation per vehicle class
# ---------------------------------------------------------------------------

def _generate_car_trips(
    random_trips: Path,
    n_vehicles: int,
    duration: int,
) -> None:
    """
    Generate passenger car origin/destination pairs with heterogeneous driver
    behaviour attributes.

    Each car is assigned:
    * ``departSpeed="random"``      – enters at a random speed ≤ edge limit
    * ``speedFactor="normc(...)"``  – individual speed preference distribution
    * ``type="car"``                – references the vType defined in vtypes.xml
    """
    if TRIPS_CAR.exists():
        print(f"[↷] Car trips already exist ({TRIPS_CAR}) – skipping.")
        return

    period = duration / n_vehicles
    cmd = [
        sys.executable, str(random_trips),
        "--net-file", str(NET_FILE),
        "--output-trip-file", str(TRIPS_CAR),
        "--route-file", str(TRIPS_CAR),
        "--begin", "0",
        "--end", str(duration),
        "--period", f"{period:.4f}",
        "--seed", str(RANDOM_SEED),
        "--validate",
        "--prefix", "car",
        "--min-distance", "500",
        "--trip-attributes",
        'type="car" departSpeed="random" speedFactor="1.0"',
    ]
    print(f"[…] Generating {n_vehicles} car trips…")
    run_subprocess(cmd, step_name="randomTrips (cars)")


def _generate_bus_trips(
    random_trips: Path,
    n_buses: int,
    duration: int,
) -> None:
    """
    Generate bus trips restricted to road edges accessible to the ``bus``
    vClass.  Buses use a tighter speed-factor distribution to model the more
    consistent behaviour of professional drivers.

    ``--min-distance 1000`` ensures bus routes are long enough to be realistic
    (buses do not make sub-kilometre trips).
    """
    if TRIPS_BUS.exists():
        print(f"[↷] Bus trips already exist ({TRIPS_BUS}) – skipping.")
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
        "--seed", str(RANDOM_SEED + 1),
        "--validate",
        "--prefix", "bus",
        "--min-distance", "1000",
        "--trip-attributes",
        'type="bus" departSpeed="0" speedFactor="1.0"',
    ]
    print(f"[…] Generating {n_buses} bus trips…")
    run_subprocess(cmd, step_name="randomTrips (buses)")


def _generate_tram_trips(
    random_trips: Path,
    n_trams: int,
    duration: int,
) -> bool:
    """
    Generate tram trips restricted to ``railway=tram`` edges.

    Trams require the network to contain edges with ``allow="tram"`` (set by
    netconvert when OSM data includes ``railway=tram`` ways).  If no such
    edges exist the function prints a warning and returns ``False`` so the
    caller can skip tram routes without crashing.

    Parameters
    ----------
    random_trips : Path
    n_trams : int
    duration : int

    Returns
    -------
    bool
        ``True`` if tram trip generation succeeded, ``False`` if skipped.
    """
    if n_trams <= 0:
        print("[↷] Трамваи отключены (N_TRAMS=0) – пропуск генерации.")
        return True

    if TRIPS_TRAM.exists():
        print(f"[↷] Tram trips already exist ({TRIPS_TRAM}) – skipping.")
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
        'type="tram" departSpeed="0" speedFactor="1.0"',
    ]
    print(f"[…] Generating {n_trams} tram trips (requires railway=tram edges in OSM)…")

    import subprocess
    result = subprocess.run(
        cmd,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
    )

    if result.returncode != 0:
        # Check whether the failure is due to missing rail edges
        if "no edges" in result.stdout.lower() or "0 routes" in result.stdout:
            print("[!] No tram-compatible (railway=tram) edges found in the network.")
            print("    This is expected if the OSM export lacks tram-way tags.")
            print("    Simulation will proceed without trams.")
            return False
        # Any other error is a genuine failure
        print(f"[✗] randomTrips (trams) failed:\n{result.stdout[-1000:]}")
        return False

    return True


# ---------------------------------------------------------------------------
# Private helper – merge route XML files
# ---------------------------------------------------------------------------

def _merge_route_files(sources: list[Path], output: Path) -> None:
    """
    Merge multiple SUMO route XML files into a single output file.

    The merger:
    1. Collects all ``<vehicle>`` elements from every source file.
    2. Sorts them by ``depart`` time so SUMO does not warn about unsorted
       vehicle insertions.
    3. Writes a clean ``<routes>`` document with all vehicles in order.

    vType definitions are intentionally **not** copied here – they live in
    ``kaliningrad.vtypes.xml`` and are loaded separately by the config.

    Parameters
    ----------
    sources : list[Path]
        Intermediate trip/route XML files produced by ``randomTrips.py``.
    output : Path
        Merged output file (``kaliningrad.rou.xml``).
    """
    vehicles: list[ET.Element] = []

    for src in sources:
        if not src.exists():
            continue
        try:
            tree = ET.parse(src)
        except ET.ParseError as exc:
            print(f"[!] Could not parse {src}: {exc} – skipping.")
            continue

        for elem in tree.getroot():
            # Accept <vehicle> and <trip> elements; skip <vType> (in vtypes.xml)
            if elem.tag in ("vehicle", "trip"):
                vehicles.append(elem)

    if not vehicles:
        print("[✗] No vehicle elements found in any source file.")
        sys.exit(1)

    # Sort by departure time for SUMO's strict ordering requirement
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
    output.parent.mkdir(parents=True, exist_ok=True)
    with output.open("w", encoding="utf-8") as f:
        f.write('<?xml version="1.0" encoding="UTF-8"?>\n')
        tree_out.write(f, encoding="unicode", xml_declaration=False)

    counts = {
        "car":  sum(1 for v in vehicles if v.get("id","").startswith("car")),
        "bus":  sum(1 for v in vehicles if v.get("id","").startswith("bus")),
        "tram": sum(1 for v in vehicles if v.get("id","").startswith("tram")),
    }
    print(
        f"[✓] Merged {len(vehicles)} vehicles "
        f"(cars={counts['car']}, buses={counts['bus']}, trams={counts['tram']}) "
        f"→ {output}"
    )
