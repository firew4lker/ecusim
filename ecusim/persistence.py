# SPDX-License-Identifier: GPL-3.0-or-later
"""Keep-alive memory (KAM) and non-volatile memory (NVM) on disk (DESIGN §10).

kam.json: adaptives, DTCs, freeze frame, monitors, Mode 06, counters, odometer, fuel, temperatures.
          Survives key-off and app restarts; wiped by "battery disconnect".
nvm.json: permanent DTCs and vehicle information. Survives a battery disconnect.
"""

from __future__ import annotations

import json
import math
import os
import sys
import time
from pathlib import Path

from .calib.engines import DEFAULT_ENGINE
from .obd.vehicle_info import VehicleInfo
from .sim import Simulator

VERSION = 1
COOLANT_SOAK_TAU_S = 6000.0
CAT_SOAK_TAU_S = 1200.0


def default_state_dir() -> Path:
    if sys.platform == "win32":
        base = Path(os.environ.get("APPDATA", Path.home() / "AppData" / "Roaming"))
    elif sys.platform == "darwin":
        base = Path.home() / "Library" / "Application Support"
    else:
        base = Path(os.environ.get("XDG_DATA_HOME", Path.home() / ".local" / "share"))
    return base / "ecusim"


def _read_plain(path: Path) -> dict:
    try:
        data = json.loads(Path(path).read_text())
    except (OSError, ValueError):
        return {}
    return data if isinstance(data, dict) else {}


def read_config(path: Path | None, section: str) -> dict:
    """One section of config.json ({} if missing or unreadable)."""
    if path is None:
        return {}
    value = _read_plain(path).get(section)
    return value if isinstance(value, dict) else {}


def write_config(path: Path | None, section: str, value: dict) -> None:
    """Replace one section of config.json, keeping the others."""
    if path is None:
        return
    path = Path(path)
    data = _read_plain(path)
    data[section] = value
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(data, indent=2))
    tmp.replace(path)


def _write_json(path: Path, data: dict) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(data, indent=1, sort_keys=True))
    os.replace(tmp, path)


def _read_json(path: Path) -> dict | None:
    try:
        data = json.loads(path.read_text())
    except (FileNotFoundError, json.JSONDecodeError, OSError):
        return None
    return data if isinstance(data, dict) and data.get("version") == VERSION else None


def capture(sim: Simulator, info: VehicleInfo) -> tuple[dict, dict]:
    """Snapshot KAM and NVM contents. Call on the simulation thread."""
    p = sim.plant
    kam = {
        "version": VERSION,
        "saved_at": time.time(),
        "engine": sim.engine,
        "ecu": sim.ecu.export_kam(),
        "tcm": sim.tcm.dtc.export() if sim.tcm is not None else None,
        "vehicle": {"odometer_m": p.vehicle.odometer_m, "trip_m": p.vehicle.trip_m, "fuel_l": p.fuel_l},
        # hybrid: the battery's charge is physical; the modules keep their learning and codes (DESIGN §18)
        "hybrid": {"soc": p.battery.soc, "age": p.battery.age, "bms_soc": sim.bms.soc, "soh": sim.bms.soh,
                   "ev_km": sim.hcm.ev_km_since_engine, "hcm_dtc": sim.hcm.dtc.export(),
                   "bms_dtc": sim.bms.dtc.export()} if sim.hcm is not None else None,
        # diesel: what the particulate filter holds is physical, it stays in the car (DESIGN §17.3)
        "dpf": {"soot_g": p.exhaust.soot_g, "ash_g": p.exhaust.ash_g} if hasattr(p.exhaust, "soot_g") else None,
        "thermal": {
            "ambient_c": sim.env.ambient_c,
            "baro_kpa": sim.env.baro_kpa,
            "coolant_c": p.thermal.coolant_c,
            "oil_c": p.thermal.oil_c,
            "cat_c": p.exhaust.cat_c,
        },
    }
    nvm = {
        "version": VERSION,
        "permanent": sim.ecu.diag.dtc.permanent,
        "tcm_permanent": sim.tcm.dtc.permanent if sim.tcm is not None else [],
        "vehicle_info": {"vin": info.vin, "calid": info.calid, "ecu_name": info.ecu_name, "region": info.region},
    }
    return kam, nvm


def soaked(temp_c: float, ambient_c: float, elapsed_s: float, tau_s: float) -> float:
    return ambient_c + (temp_c - ambient_c) * math.exp(-max(0.0, elapsed_s) / tau_s)


class StateStore:
    def __init__(self, directory: Path | str):
        self.dir = Path(directory)
        self.kam_path = self.dir / "kam.json"
        self.nvm_path = self.dir / "nvm.json"

    def save(self, kam: dict, nvm: dict) -> None:
        _write_json(self.kam_path, kam)
        _write_json(self.nvm_path, nvm)

    def load(self) -> tuple[dict | None, dict | None]:
        return _read_json(self.kam_path), _read_json(self.nvm_path)

    def wipe_kam(self) -> None:
        try:
            self.kam_path.unlink()
        except FileNotFoundError:
            pass

    @staticmethod
    def vehicle_info(nvm: dict | None) -> VehicleInfo:
        if not nvm or "vehicle_info" not in nvm:
            return VehicleInfo()
        try:
            return VehicleInfo(**nvm["vehicle_info"])
        except (TypeError, ValueError):
            return VehicleInfo()

    @staticmethod
    def build_sim(kam: dict | None, nvm: dict | None, ambient_c: float | None = None,
                  now: float | None = None, gearbox: str = "manual", engine: str = DEFAULT_ENGINE) -> Simulator:
        """New simulator restored from KAM/NVM, with the engine soaked for the real time elapsed.

        The ECM's memory (learned values, codes) belongs to the engine it was saved with; with a different
        engine fitted the ECM starts empty, as after a reflash (DESIGN §16.1)."""
        th = (kam or {}).get("thermal", {})
        amb = ambient_c if ambient_c is not None else float(th.get("ambient_c", 15.0))
        sim = Simulator(ambient_c=amb, baro_kpa=float(th.get("baro_kpa", 101.3)), gearbox=gearbox, engine=engine)
        same_ecm = (kam or {}).get("engine", DEFAULT_ENGINE) == engine
        if kam:
            elapsed = (now or time.time()) - float(kam.get("saved_at", 0.0))
            coolant = soaked(float(th.get("coolant_c", amb)), amb, elapsed, COOLANT_SOAK_TAU_S)
            if coolant > amb + 1.0:
                sim.plant.set_warm(
                    coolant_c=coolant,
                    oil_c=soaked(float(th.get("oil_c", amb)), amb, elapsed, COOLANT_SOAK_TAU_S),
                    cat_c=soaked(float(th.get("cat_c", amb)), amb, elapsed, CAT_SOAK_TAU_S),
                )
                sim.sensors = type(sim.sensors)(sim.rng)
                sim.readings = sim.sensors.update(sim.dt, sim.plant, sim.ecu.act, sim.driver)
            veh = kam.get("vehicle", {})
            sim.plant.vehicle.odometer_m = float(veh.get("odometer_m", 0.0))
            sim.plant.vehicle.trip_m = float(veh.get("trip_m", 0.0))
            sim.plant.fuel_l = float(veh.get("fuel_l", sim.plant.fuel_l))
            hyb = kam.get("hybrid")
            if hyb and sim.hcm is not None and same_ecm:
                sim.plant.battery.soc = float(hyb.get("soc", sim.plant.battery.soc))
                sim.bms.soc = float(hyb.get("bms_soc", sim.bms.soc))
                sim.bms.soh = float(hyb.get("soh", sim.bms.soh))
                sim.hcm.ev_km_since_engine = float(hyb.get("ev_km", 0.0))
                sim.hcm.dtc.load(hyb.get("hcm_dtc", {}))
                sim.bms.dtc.load(hyb.get("bms_dtc", {}))
            dpf = kam.get("dpf")
            if dpf and hasattr(sim.plant.exhaust, "soot_g"):
                sim.plant.exhaust.soot_g = float(dpf.get("soot_g", sim.plant.exhaust.soot_g))
                sim.plant.exhaust.ash_g = float(dpf.get("ash_g", sim.plant.exhaust.ash_g))
            if same_ecm:
                sim.ecu.import_kam(kam.get("ecu", {}))
            if sim.tcm is not None and kam.get("tcm"):
                sim.tcm.dtc.load(kam["tcm"])
        if nvm and sim.tcm is not None:
            from .ecu.diag.dtc import DtcRecord

            tdtc = sim.tcm.dtc
            for code in nvm.get("tcm_permanent", []):
                tdtc.records.setdefault(code, DtcRecord(code)).permanent = True
        if nvm and same_ecm:
            dtc = sim.ecu.diag.dtc
            for code in nvm.get("permanent", []):
                if code in dtc.records:
                    dtc.records[code].permanent = True
                else:
                    from .ecu.diag.dtc import DtcRecord

                    dtc.records[code] = DtcRecord(code, permanent=True)
            dtc.version += 1
        return sim
