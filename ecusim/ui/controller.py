# SPDX-License-Identifier: GPL-3.0-or-later
"""Glue between the UI and the simulation: owns the simulator, real-time runner, OBD server, CAN link
and the persisted ECU memory.

Qt-free so it can be scripted and tested without a display.
"""

from __future__ import annotations

import math
import threading
from pathlib import Path

from ..calib.engines import DEFAULT_ENGINE, ENGINES, variant
from ..elm.emulator import CarLink
from ..elm.manager import ElmManager
from ..faults.manager import FaultSetting
from ..faults.presets import PresetStore
from ..obd.can_transport import CanConfig, EcuCanServer
from ..obd.server import ObdServer, hybrid_module_server, tcm_server
from ..obd.vehicle_info import BmsInfo, HcmInfo, TcmInfo, VehicleInfo
from ..persistence import CAT_SOAK_TAU_S, COOLANT_SOAK_TAU_S, StateStore, capture, read_config, soaked, write_config
from ..runtime import RealtimeRunner
from ..sim import GEARBOXES, Simulator


def _clear_module(name: str):
    """Mode 04 to a hybrid module: clears that module's own codes."""

    def apply(s) -> None:
        m = getattr(s, name, None)
        if m is not None:
            m.dtc.clear()

    return apply


class SimController:
    def __init__(self, ambient_c: float | None = None, baro_kpa: float = 101.3, info: VehicleInfo | None = None,
                 time_scale: float = 1.0, state_dir: Path | str | None = None, gearbox: str | None = None,
                 engine: str | None = None):
        self.store = StateStore(state_dir) if state_dir is not None else None
        kam = nvm = None
        if self.store is not None:
            kam, nvm = self.store.load()
        self.info = info or StateStore.vehicle_info(nvm)
        self.config_path = Path(state_dir) / "config.json" if state_dir is not None else None
        gb = gearbox or read_config(self.config_path, "vehicle").get("gearbox", "manual")
        gearbox = gb if gb in GEARBOXES else "manual"
        self._gearbox_choice = gearbox  # manual or automatic: what a conventional engine gets after a hybrid
        en = engine or read_config(self.config_path, "vehicle").get("engine", DEFAULT_ENGINE)
        engine = en if en in ENGINES else DEFAULT_ENGINE
        self.info.fit_engine(engine)
        if kam or nvm:
            self.sim = StateStore.build_sim(kam, nvm, ambient_c, gearbox=gearbox, engine=engine)
        else:
            self.sim = Simulator(ambient_c=15.0 if ambient_c is None else ambient_c, baro_kpa=baro_kpa,
                                 gearbox=gearbox, engine=engine)
        self.sim.ecu.region = self.info.region
        self.runner = RealtimeRunner(self.sim, time_scale)
        self.obd = ObdServer(lambda: self.runner.diag_source(), self.info, on_clear=self._mode04)
        # The TCM (automatic gearbox) answers as a second module; silent while the car has the manual
        self.obd_tcm = tcm_server(lambda: self.runner.latest_tcm, TcmInfo(vin=self.info.vin, region=self.info.region),
                                  on_clear=self._tcm_mode04)
        # The hybrid's control module and battery module (DESIGN §18.5); silent on the other cars
        self.obd_hcm = hybrid_module_server(lambda: self.runner.latest_hcm,
                                            HcmInfo(vin=self.info.vin, region=self.info.region), {0x0D},
                                            on_clear=lambda: self.runner.submit(_clear_module("hcm")))
        self.obd_bms = hybrid_module_server(lambda: self.runner.latest_bms,
                                            BmsInfo(vin=self.info.vin, region=self.info.region), {0x5B},
                                            on_clear=lambda: self.runner.submit(_clear_module("bms")))
        self.modules = [("TCM", self.obd_tcm.handle), ("HCM", self.obd_hcm.handle), ("BMS", self.obd_bms.handle)]
        self.can: EcuCanServer | None = None
        self.can_cfg: CanConfig | None = None
        self.can_error = ""
        self.fault_settings: dict[str, FaultSetting] = {}  # UI-side mirror of the active faults
        self.presets = PresetStore(Path(state_dir) / "presets.json" if state_dir is not None else None)
        self.runner.start()
        car = CarLink(self.obd.handle, self.runner.powered, lambda: float(self.runner.latest.get("vbatt", 12.6)),
                      self._car_bus, modules=self.modules)
        self.elm = ElmManager(car, self.config_path)

    @property
    def gearbox(self) -> str:
        return self.current_sim.gearbox

    def set_gearbox(self, gearbox: str) -> None:
        """Fit the manual or the automatic gearbox (DESIGN §15.1). It changes the car: key off first."""
        if gearbox not in GEARBOXES:
            raise ValueError(gearbox)
        self._gearbox_choice = gearbox
        if gearbox == self.gearbox:
            return

        def build(old: Simulator) -> Simulator:
            new = Simulator(ambient_c=old.env.ambient_c, baro_kpa=old.env.baro_kpa, gearbox=gearbox, engine=old.engine)
            th = old.plant.thermal
            if th.coolant_c > old.env.ambient_c + 1.0:
                new.plant.set_warm(th.coolant_c, th.oil_c, old.plant.exhaust.cat_c)
                new.sensors = type(new.sensors)(new.rng)
                new.readings = new.sensors.update(new.dt, new.plant, new.ecu.act, new.driver)
            return new

        self._replace(build)
        try:
            write_config(self.config_path, "vehicle", dict(read_config(self.config_path, "vehicle"), gearbox=gearbox))
        except OSError:
            pass

    @property
    def engine(self) -> str:
        return self.current_sim.engine

    def set_engine(self, engine: str) -> None:
        """Fit the 1.6 or the 2.0 (DESIGN §16.1) with its own ECU calibration, like a reflash: the ECM's codes,
        learned values and readiness start empty; the TCM keeps its memory. Key off first."""
        if engine not in ENGINES:
            raise ValueError(engine)
        if engine == self.engine:
            return

        def build(old: Simulator) -> Simulator:
            # leaving a hybrid (its eCVT): the conventional engines get the manual or automatic chosen before
            gearbox = old.gearbox if old.gearbox in GEARBOXES else self._gearbox_choice
            new = Simulator(ambient_c=old.env.ambient_c, baro_kpa=old.env.baro_kpa, gearbox=gearbox, engine=engine)
            th = old.plant.thermal
            if th.coolant_c > old.env.ambient_c + 1.0:
                new.plant.set_warm(th.coolant_c, th.oil_c, old.plant.exhaust.cat_c)
                new.sensors = type(new.sensors)(new.rng)
                new.readings = new.sensors.update(new.dt, new.plant, new.ecu.act, new.driver)
            return new

        self._replace(build, keep_ecm=False)
        self.info.fit_engine(engine)
        self.obd_tcm.info.fit_engine(engine)  # same car, same VIN
        try:
            write_config(self.config_path, "vehicle", dict(read_config(self.config_path, "vehicle"), engine=engine))
        except OSError:
            pass

    @property
    def engine_name(self) -> str:
        return variant(self.engine).name

    @property
    def family(self) -> str:
        """Engine family of the fitted engine: "petrol" or "diesel"."""
        return variant(self.engine).family

    # ------------------------------------------------------------------ diesel (DESIGN §17.9)
    def start_service_regen(self) -> None:
        """Scan-tool service function: regenerate the DPF now (engine running, warm, standing in neutral)."""
        self.runner.submit(lambda s: s.ecu.start_service_regen() if hasattr(s.ecu, "start_service_regen") else None)

    def set_soot(self, grams: float) -> None:
        """Environment preset: how much soot the DPF holds (instead of hours of driving)."""

        def apply(s: Simulator) -> None:
            ex = s.plant.exhaust
            if hasattr(ex, "soot_g"):
                ex.soot_g = float(grams)

        self.runner.submit(apply)

    def _car_bus(self) -> tuple[bool, int, int | None]:
        """The simulated car's CAN settings, as an ELM327 would find them."""
        c = self.can_cfg
        if c is None:
            return False, 500_000, 0xAA
        return c.extended, c.bitrate, c.padding

    # ------------------------------------------------------------------ state
    @property
    def latest(self) -> dict:
        return self.runner.latest

    @property
    def latest_diag(self) -> dict:
        return self.runner.latest_diag

    @property
    def current_sim(self) -> Simulator:
        return self.runner.sim

    def call(self, fn, timeout: float = 2.0):
        """Run ``fn(sim)`` on the simulation thread and return its result."""
        done = threading.Event()
        box: dict = {}

        def wrapper(sim: Simulator) -> None:
            try:
                box["v"] = fn(sim)
            finally:
                done.set()

        self.runner.submit(wrapper)
        if not done.wait(timeout):
            raise TimeoutError("simulation thread did not respond")
        return box.get("v")

    # ------------------------------------------------------------------ CAN
    def connect_can(self, cfg: CanConfig) -> None:
        self.disconnect_can()
        srv = EcuCanServer(cfg, self.obd.handle, self.runner.powered, modules=self.modules)
        try:
            srv.start()
        except Exception as e:  # python-can raises many types depending on the backend
            self.can_error = f"{type(e).__name__}: {e}"
            raise
        self.can, self.can_cfg, self.can_error = srv, cfg, ""

    def disconnect_can(self) -> None:
        if self.can is not None:
            self.can.stop()
        self.can = None

    # ------------------------------------------------------------------ driver
    def set_driver(self, **fields) -> None:
        def apply(s: Simulator) -> None:
            for k, v in fields.items():
                setattr(s.driver, k, v)

        self.runner.submit(apply)

    def set_key(self, key: str) -> None:
        self.set_driver(key=key)

    def shift(self, gear: int) -> None:
        self.set_driver(gear=gear)

    # ------------------------------------------------------------------ automatic gearbox
    def set_selector(self, pos: str) -> None:
        """Move the selector. Shift interlock: leaving P needs the brake pressed."""

        def apply(s: Simulator) -> None:
            d = s.driver
            if s.tcm is None and s.hcm is None:
                return
            if pos not in ("PRNDM" if s.tcm is not None else "PRNDB"):
                return
            if d.selector == "P" and pos != "P" and d.brake < 0.05:
                s.selector_refused_t = s.t
                return
            if pos == "M":
                d.gear = max(1, s.tcm.gear)
            d.selector = pos

        self.runner.submit(apply)

    # ------------------------------------------------------------------ hybrid (DESIGN §18.8)
    def set_ev_mode(self, on: bool) -> None:
        self.runner.submit(lambda s: setattr(s.hcm, "ev_button", bool(on)) if s.hcm is not None else None)

    def set_inspection(self, on: bool) -> None:
        """Inspection mode: the hybrid's engine keeps running (emission tests, completing readiness)."""
        self.runner.submit(lambda s: setattr(s.ecu, "inspection", bool(on)) if s.hcm is not None else None)

    def set_plugged(self, on: bool) -> None:
        self.runner.submit(lambda s: setattr(s.plant, "plug_connected", bool(on)) if s.hcm is not None else None)

    def set_charger_kw(self, kw: float) -> None:
        self.runner.submit(lambda s: setattr(s.plant, "charger_kw", float(kw)) if s.hcm is not None else None)

    def set_charge_target(self, pct: float) -> None:
        self.runner.submit(lambda s: setattr(s.bms, "charge_target", pct / 100.0) if s.bms is not None else None)

    @property
    def plug_in(self) -> bool:
        h = getattr(self.current_sim.plant, "hybrid", None)
        return bool(h is not None and h.plug_in)

    def tip(self, step: int) -> None:
        """+ / - : one gear up or down in manual mode; from D it switches to M."""

        def apply(s: Simulator) -> None:
            d = s.driver
            if s.tcm is None or d.selector not in ("D", "M"):
                return
            base = d.gear if d.selector == "M" else max(1, s.tcm.gear)
            d.gear = int(min(6, max(1, base + step)))
            d.selector = "M"

        self.runner.submit(apply)

    def manual_gear(self, gear: int) -> None:
        """1-6 in manual mode."""
        self.runner.submit(lambda s: setattr(s.driver, "gear", gear) if s.driver.selector == "M" else None)

    def set_trailer(self, kg: float) -> None:
        self.runner.submit(lambda s: setattr(s.plant.vehicle, "trailer_kg", max(0.0, kg)))

    # ------------------------------------------------------------------ environment
    def set_ambient(self, c: float) -> None:
        self.runner.submit(lambda s: setattr(s.env, "ambient_c", c))

    def set_baro(self, kpa: float) -> None:
        self.runner.submit(lambda s: setattr(s.env, "baro_kpa", kpa))

    def set_grade(self, pct: float) -> None:
        self.runner.submit(lambda s: setattr(s.plant.vehicle, "grade_pct", pct))

    def set_fuel_pct(self, pct: float) -> None:
        self.runner.submit(lambda s: setattr(s.plant, "fuel_l", s.plant.tank_l * pct / 100.0))

    def reset_trip(self) -> None:
        self.runner.submit(lambda s: setattr(s.plant.vehicle, "trip_m", 0.0))

    def reset_odometer(self) -> None:
        """Odometer and trip back to zero (as after fitting a new instrument cluster)."""

        def apply(s: Simulator) -> None:
            s.plant.vehicle.odometer_m = 0.0
            s.plant.vehicle.trip_m = 0.0

        self.runner.submit(apply)

    def set_time_scale(self, x: float) -> None:
        self.runner.time_scale = x

    def set_paused(self, paused: bool) -> None:
        self.runner.paused = paused

    # ------------------------------------------------------------------ diagnostics
    def _mode04(self) -> None:
        """Mode 04 from a scan tool (already validated by the server)."""
        self.runner.submit(lambda s: s.ecu.diag.clear())

    def _tcm_mode04(self) -> None:
        """Mode 04 received by the TCM: it clears its own codes."""
        self.runner.submit(lambda s: s.tcm.dtc.clear() if s.tcm is not None else None)

    def clear_codes(self) -> None:
        """Like a scan tool's clear codes: every module clears its own."""

        def clear(s: Simulator) -> None:
            s.ecu.diag.clear()
            if s.tcm is not None:
                s.tcm.dtc.clear()

        self.runner.submit(clear)

    def set_monitor_force(self, key: str, mode: str) -> None:
        self.runner.submit(lambda s: setattr(s.ecu.diag.monitor(key), "force", mode))

    def battery_disconnect(self) -> None:
        """Key off and lose keep-alive memory; permanent DTCs (non-volatile) survive."""

        def apply(s: Simulator) -> None:
            perm = s.ecu.diag.dtc.permanent
            s.driver.key = "off"
            gearbox = s.ecu.gearbox
            s.ecu = type(s.ecu)(region=s.ecu.region, cal=s.ecu.cal)
            s.ecu.gearbox = gearbox
            s.ecu.diag.dtc.load_permanent_only(perm)

        self.runner.submit(apply)
        if self.store is not None:
            self.store.wipe_kam()

    # ------------------------------------------------------------------ faults
    def set_fault(self, setting: FaultSetting) -> None:
        copy = FaultSetting.from_dict(setting.to_dict())
        self.fault_settings[setting.key] = copy
        self.runner.submit(lambda s: s.faults.set(FaultSetting.from_dict(copy.to_dict())))

    def clear_fault(self, key: str) -> None:
        self.fault_settings.pop(key, None)
        self.runner.submit(lambda s: s.faults.clear(key))

    def clear_all_faults(self) -> None:
        self.fault_settings.clear()
        self.runner.submit(lambda s: s.faults.clear_all())

    def apply_preset(self, preset: dict) -> None:
        """Environment, engine state, codes and faults from a preset."""
        self.clear_all_faults()
        soak = preset.get("soak")
        if "ambient" in preset:
            self.set_ambient(float(preset["ambient"]))
        if soak == "cold":
            self.reset_cold(preset.get("ambient"))
        elif soak == "warm":
            self.warm_restart()
        if preset.get("clear_codes"):
            self.clear_codes()
        for f in preset.get("faults", []):
            self.set_fault(FaultSetting.from_dict(f))

    def save_preset(self, name: str) -> None:
        self.presets.save({
            "name": name,
            "ambient": self.current_sim.env.ambient_c,
            "faults": [s.to_dict() for s in self.fault_settings.values()],
        })

    # ------------------------------------------------------------------ resets / soak
    def _carry_over(self, old: Simulator, new: Simulator, keep_ecm: bool = True) -> None:
        """Keep what survives a key cycle: odometer, fuel, the ECU's keep-alive memory, active faults.
        ``keep_ecm=False``: the ECM was reflashed for another engine and starts with an empty memory."""
        for s in old.faults.active.values():
            new.faults.set(FaultSetting.from_dict(s.to_dict()))
        new.ecu.region = old.ecu.region
        new.plant.vehicle.odometer_m = old.plant.vehicle.odometer_m
        new.plant.vehicle.trip_m = old.plant.vehicle.trip_m
        new.plant.fuel_l = old.plant.fuel_l
        old.driver.key = "off"
        old.ecu.step(old.dt, old.readings, "off")  # end the drive cycle properly
        if keep_ecm:
            new.ecu.import_kam(old.ecu.export_kam())
        if old.tcm is not None:
            old.tcm.power_down()
            if new.tcm is not None:
                new.tcm.dtc.load(old.tcm.dtc.export())
        if old.hcm is not None and new.hcm is not None and old.engine == new.engine:
            # the same battery, still as charged; the modules keep their learning and codes (the hybrid and the
            # plug-in have different batteries and modules: changing between them starts the new one fresh)
            new.plant.battery.soc = old.plant.battery.soc
            new.plant.battery.age = old.plant.battery.age
            new.bms.soc, new.bms.soh = old.bms.soc, old.bms.soh
            new.hcm.ev_km_since_engine = old.hcm.ev_km_since_engine
            new.hcm.dtc.load(old.hcm.dtc.export())
            new.bms.dtc.load(old.bms.dtc.export())
            new.plant.plug_connected = old.plant.plug_connected
            new.plant.charger_kw = old.plant.charger_kw
        if hasattr(old.plant.exhaust, "soot_g") and hasattr(new.plant.exhaust, "soot_g"):
            new.plant.exhaust.soot_g = old.plant.exhaust.soot_g  # the same filter, still as full
            new.plant.exhaust.ash_g = old.plant.exhaust.ash_g
        new.plant.vehicle.trailer_kg = old.plant.vehicle.trailer_kg

    def _replace(self, build, keep_ecm: bool = True) -> None:
        def apply(old: Simulator) -> None:
            new = build(old)
            self._carry_over(old, new, keep_ecm)
            self.runner.sim = new

        self.runner.submit(apply)

    def reset_cold(self, ambient_c: float | None = None) -> None:
        """Engine left standing overnight: everything at ambient, key off."""

        def build(old: Simulator) -> Simulator:
            amb = old.env.ambient_c if ambient_c is None else ambient_c
            return Simulator(ambient_c=amb, baro_kpa=old.env.baro_kpa, gearbox=old.gearbox, engine=old.engine)

        self._replace(build)

    def warm_restart(self) -> None:
        """Engine stopped a few minutes ago: hot coolant and catalyst, key off."""

        def build(old: Simulator) -> Simulator:
            new = Simulator(ambient_c=old.env.ambient_c, baro_kpa=old.env.baro_kpa, gearbox=old.gearbox, engine=old.engine)
            new.plant.set_warm()
            new.sensors = type(new.sensors)(new.rng)
            new.readings = new.sensors.update(new.dt, new.plant, new.ecu.act, new.driver)
            return new

        self._replace(build)

    def soak(self, hours: float) -> None:
        """Key off and let the engine cool for ``hours`` (analytic cool-down)."""

        def build(old: Simulator) -> Simulator:
            amb = old.env.ambient_c
            s = hours * 3600.0
            p = old.plant
            new = Simulator(ambient_c=amb, baro_kpa=old.env.baro_kpa, gearbox=old.gearbox, engine=old.engine)
            coolant = soaked(p.thermal.coolant_c, amb, s, COOLANT_SOAK_TAU_S)
            if coolant > amb + 1.0:
                new.plant.set_warm(coolant, soaked(p.thermal.oil_c, amb, s, COOLANT_SOAK_TAU_S),
                                   soaked(p.exhaust.cat_c, amb, s, CAT_SOAK_TAU_S))
                new.sensors = type(new.sensors)(new.rng)
                new.readings = new.sensors.update(new.dt, new.plant, new.ecu.act, new.driver)
            new.ecu.cat_est_c = amb + (old.ecu.cat_est_c - amb) * math.exp(-s / 600.0)
            return new

        self._replace(build)

    # ------------------------------------------------------------------ persistence
    def save(self) -> None:
        if self.store is None:
            return
        kam, nvm = self.call(lambda s: capture(s, self.info))
        self.store.save(kam, nvm)

    def shutdown(self) -> None:
        if getattr(self, "_shut_down", False):
            return
        self._shut_down = True
        self.disconnect_can()
        self.elm.stop_all()
        try:
            self.elm.save()
        except OSError:
            pass
        try:
            self.save()
        except TimeoutError:
            pass
        self.runner.stop()
