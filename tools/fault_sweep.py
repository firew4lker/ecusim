#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Run every fault (and every sensor failure mode) through a standard drive cycle in parallel and
print which DTCs the ECU set, next to what the catalogue expects. Takes ~2.5 minutes on 8 cores.

    python3 tools/fault_sweep.py                           # 1.6, engine faults on the manual car
    python3 tools/fault_sweep.py --engine 2.0 --automatic  # 2.0, every fault on the automatic car
    python3 tools/fault_sweep.py --engine 1.6d             # the diesel's faults (petrol-only ones are skipped)
    python3 tools/fault_sweep.py --engine 2.0p             # the plug-in hybrid (eCVT cycle; charger faults plugged in)

On the hybrids the engine's own faults run in inspection mode (the engine keeps running), as a technician
would test them: otherwise the engine may hardly run in a short drive and its monitors never get a chance.

Transmission faults always run on the automatic car.
"""

from __future__ import annotations

import argparse
import sys
import time
from multiprocessing import Pool
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from ecusim.calib.engines import ENGINES, variant  # noqa: E402
from ecusim.driving import automatic_drive_cycle, standard_drive_cycle  # noqa: E402
from ecusim.faults.catalog import BY_KEY, FAULTS, SENSOR, applies  # noqa: E402
from ecusim.faults.manager import FaultSetting  # noqa: E402
from ecusim.sim import Simulator  # noqa: E402

COLD = {"wb_heater", "nb_heater", "thermostat_open", "evap_leak", "gas_cap", "vent", "purge_closed", "purge_open",
        "s_ect", "glow_plug", "glow_module"}


def run(key: str, mode: str, engine: str = "1.6", all_auto: bool = False):
    cold = key in COLD
    hybrid = variant(engine).family == "hybrid"
    auto = all_auto or BY_KEY[key].needs == "automatic" or hybrid  # the hybrid drives like an automatic
    sim = Simulator(ambient_c=20.0, seed=3, gearbox="automatic" if auto else "manual", engine=engine)
    if not cold:
        sim.plant.set_warm()
        sim.sensors = type(sim.sensors)(sim.rng)
    sim.faults.set(FaultSetting(key, mode=mode, cylinder=3))
    sim.run(0.1)
    started = sim.start_engine(max_crank_s=8.0) > 0
    if hybrid and BY_KEY[key].family != "hybrid":
        sim.ecu.inspection = True
    if started:
        (automatic_drive_cycle if auto else standard_drive_cycle)(sim, cruise_s=400.0 if cold else 150.0)
    if hybrid and BY_KEY[key].needs == "plugin":
        sim.driver.key = "off"  # park, switch off and plug in: the charger faults show while charging
        sim.plant.plug_connected = True
        sim.run(60.0)
    d = sim.ecu.diag
    codes = sorted(set(d.dtc.pending) | set(d.dtc.confirmed))
    if sim.tcm is not None:  # the TCM's own memory, as a scan tool reads it from the second module
        codes += [f"TCM:{c}" for c in sorted(set(sim.tcm.dtc.pending) | set(sim.tcm.dtc.confirmed))]
    for name in ("hcm", "bms"):  # the hybrid's modules
        m = getattr(sim, name)
        if m is not None:
            codes += [f"{name.upper()}:{c}" for c in sorted(set(m.dtc.pending) | set(m.dtc.confirmed))]
    limp = sim.ecu.limp or bool(sim.tcm and sim.tcm.limp) or bool(sim.hcm and (sim.hcm.engine_failed
                                                                                or sim.hcm.mg1_failed or sim.hcm.mg2_failed))
    return key, mode, started, codes, limp


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--engine", choices=list(ENGINES), default="1.6")
    ap.add_argument("--automatic", action="store_true", help="run the engine faults on the automatic car too")
    args = ap.parse_args()
    v = variant(args.engine)
    family = v.family
    gearbox = "ecvt" if family == "hybrid" else "automatic"
    plug_in = bool(v.hybrid and v.hybrid.plug_in)
    jobs = [(d.key, m, args.engine, args.automatic) for d in FAULTS if applies(d, family, gearbox, plug_in)
            for m in (d.modes if d.kind == SENSOR else ("",))]
    t0 = time.time()
    with Pool(8) as pool:
        for key, mode, started, dtcs, limp in pool.starmap(run, jobs):
            extra = ("" if started else " NO START") + (" LIMP" if limp else "")
            d = BY_KEY[key]
            exp = d.expected_diesel if family == "diesel" and d.expected_diesel else d.expected
            print(f"{key:18s} {mode:10s} {' '.join(dtcs) or '-':40s}{extra:10s} expected: {exp}")
    print(f"{len(jobs)} runs in {time.time() - t0:.0f} s")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
