# SPDX-License-Identifier: GPL-3.0-or-later
"""Fault catalogue (DESIGN §8.1). Every fault acts on the plant or the sensor layer only."""

from __future__ import annotations

import math
from dataclasses import dataclass, field, replace
from typing import TYPE_CHECKING, Callable

from ..sensors.faults import (
    GAIN,
    NOISY,
    OFFSET,
    OPEN,
    SHORT_GND,
    SHORT_V,
    SLOW,
    STUCK,
)

if TYPE_CHECKING:
    from ..sim import Simulator

TOGGLE, SEVERITY, SENSOR = "toggle", "severity", "sensor"


@dataclass(frozen=True)
class FaultDef:
    key: str
    group: str
    name: str
    kind: str
    expected: str = ""
    # severity faults
    unit: str = ""
    lo: float = 0.0
    hi: float = 1.0
    default: float = 1.0
    nominal: float = 0.0
    per_cylinder: bool = False  # chosen per index: cylinder 1-4 by default (see index_name / index_labels)
    apply: Callable[["Simulator", float, int], None] | None = None  # (sim, value, 0-based index)
    index_name: str = "Cylinder"
    index_labels: tuple[str, ...] = ("1", "2", "3", "4")
    needs: str = ""  # "automatic": only on a car with the automatic gearbox
    family: str = ""  # "petrol" / "diesel": only on that engine family ("" = both)
    expected_diesel: str = ""  # what a shared fault does on the diesel, where it differs
    # sensor faults
    channel: str = ""
    modes: tuple[str, ...] = ()
    amounts: dict = field(default_factory=dict)  # mode -> (unit, lo, hi, default, scale)


def _hole_cda(d_mm: float) -> float:
    return 0.6 * math.pi * (d_mm / 2000.0) ** 2


def _set_list(attr_path: str):
    def apply(sim: "Simulator", v: float, cyl: int) -> None:
        obj = sim.plant
        *parts, last = attr_path.split(".")
        for p in parts:
            obj = getattr(obj, p)
        getattr(obj, last)[cyl] = v

    return apply


def _auto(fn):
    """Apply only on a car with the automatic gearbox: fn(gearbox, value, index)."""

    def apply(sim: "Simulator", v: float, idx: int) -> None:
        box = sim.plant.vehicle.auto
        if box is not None:
            fn(box, v, idx)

    return apply


def _slip(box, v: float, idx: int) -> None:
    if v > 0.0:
        box.slip_gear, box.slip_severity = idx + 1, v / 100.0
    elif box.slip_gear == idx + 1:
        box.slip_gear, box.slip_severity = None, 0.0


def _set(attr_path: str, transform=lambda v: v):
    def apply(sim: "Simulator", v: float, cyl: int) -> None:
        root, _, rest = attr_path.partition(":")
        obj = {"plant": sim.plant, "sensors": sim.sensors, "env": sim.env}[root]
        *parts, last = rest.split(".")
        for p in parts:
            obj = getattr(obj, p)
        setattr(obj, last, transform(v))

    return apply


_TEMP = {OFFSET: ("°C", -60, 60, -25, 1.0), STUCK: ("", 0, 0, 0, 1.0), SLOW: ("s", 1, 120, 30, 1.0),
         NOISY: ("°C", 0, 20, 5, 1.0)}
_PCT = {OFFSET: ("%", -30, 30, 10, 0.01), GAIN: ("%", -50, 50, -20, 0.01), STUCK: ("", 0, 0, 0, 1.0),
        SLOW: ("s", 0.05, 2, 0.5, 1.0), NOISY: ("%", 0, 10, 2, 0.01)}
_CIRCUIT = (OPEN, SHORT_GND, SHORT_V)

FAULTS: list[FaultDef] = [
    # ---------------------------------------------------------------- air
    FaultDef("vacuum_leak", "Air", "Vacuum leak", SEVERITY, "lean, LTFT up at idle, high idle → P0171",
             "mm hole", 0.5, 8.0, 2.6, 0.0,
             apply=lambda s, v, c: setattr(s.plant.air, "vacuum_leak_cda_m2", _hole_cda(v))),
    FaultDef("pcv_hose", "Air", "PCV hose disconnected", TOGGLE,
             "unmetered air beyond trim authority: lean misfire, high idle → P0171, P030x",
             apply=lambda s, v, c: setattr(s.plant.air, "vacuum_leak_cda_m2", _hole_cda(4.5 * v))),
    FaultDef("dirty_maf", "Air", "Dirty MAF sensor", SEVERITY, "under-reads at load → P0171, severe → P0101",
             "% low", 5, 60, 40, 0, apply=_set("sensors:maf_contamination", lambda v: v / 100.0)),
    FaultDef("air_filter", "Air", "Restricted air filter", SEVERITY, "less power at WOT, usually no DTC",
             "× drop", 1, 20, 8, 1, apply=_set("plant:air.filter_restriction")),
    FaultDef("throttle_deposit", "Air", "Dirty throttle body", SEVERITY, "idle air learn compensates, no DTC",
             "%", 10, 100, 70, 0, apply=_set("plant:air.throttle_deposit", lambda v: v / 100.0)),
    FaultDef("throttle_stuck", "Air", "Throttle blade stuck", SEVERITY, "→ P2101, limp home, EPC",
             "% open", 0, 30, 4, -1,
             apply=lambda s, v, c: setattr(s.plant.air, "throttle_stuck", None if v < 0 else v / 100.0)),
    # ---------------------------------------------------------------- fuel
    FaultDef("fuel_pressure", "Fuel", "Low fuel pressure (weak pump)", SEVERITY, "lean at load → P0171",
             "% of nominal", 30, 95, 50, 100, apply=_set("plant:fuel_pressure_factor", lambda v: v / 100.0)),
    FaultDef("fuel_pump", "Fuel", "Fuel pump failed", TOGGLE, "engine dies / will not start",
             apply=_set("plant:fuel_pressure_factor", lambda v: 0.0 if v else 1.0)),
    FaultDef("injector_clogged", "Fuel", "Clogged injector", SEVERITY, "lean cylinder, misfire → P030x",
             "% flow", 20, 95, 60, 100, per_cylinder=True,
             apply=lambda s, v, c: s.plant.fuel.injector_health.__setitem__(c, v / 100.0)),
    FaultDef("injector_leak", "Fuel", "Leaking injector", SEVERITY, "rich, hard hot start → P0172",
             "mg/s", 5, 120, 70, 0, per_cylinder=True,
             apply=lambda s, v, c: s.plant.fuel.injector_leak_kgps.__setitem__(c, v * 1e-6)),
    FaultDef("injector_open", "Fuel", "Injector open circuit", TOGGLE, "→ P020x + P030x, MIL flashing",
             per_cylinder=True,
             apply=lambda s, v, c: s.plant.fuel.injector_health.__setitem__(c, 0.0 if v else 1.0)),
    FaultDef("purge_open", "Fuel", "Purge valve stuck open", TOGGLE, "rich idle with a loaded canister → P0496",
             apply=lambda s, v, c: setattr(s.plant.evap, "purge_stuck", "open" if v else None)),
    FaultDef("purge_closed", "Fuel", "Purge valve stuck closed", TOGGLE, "→ P0441",
             apply=lambda s, v, c: setattr(s.plant.evap, "purge_stuck", "closed" if v else None)),
    FaultDef("bad_fuel", "Fuel", "Low-octane fuel", SEVERITY, "knock retard, less power, no DTC",
             "RON", 80, 94, 87, 95, apply=_set("env:fuel_octane")),
    # ---------------------------------------------------------------- ignition
    FaultDef("coil", "Ignition", "Ignition coil failed", TOGGLE, "→ P035x + P030x, injector cut",
             per_cylinder=True, apply=lambda s, v, c: s.plant.engine.coil_failed.__setitem__(c, bool(v))),
    FaultDef("plug", "Ignition", "Worn spark plug", SEVERITY, "misfire under load → P030x",
             "wear %", 10, 100, 70, 0, per_cylinder=True,
             apply=lambda s, v, c: s.plant.engine.plug_wear.__setitem__(c, v / 100.0)),
    FaultDef("random_misfire", "Ignition", "Random misfire", SEVERITY, "→ P0300",
             "% events", 1, 20, 6, 0,
             apply=lambda s, v, c: s.plant.engine.__setattr__("misfire_fault", [v / 100.0] * 4)),
    # ---------------------------------------------------------------- mechanical
    FaultDef("compression", "Mechanical", "Low compression", SEVERITY, "misfire at idle → P030x",
             "% of normal", 40, 95, 60, 100, per_cylinder=True,
             apply=lambda s, v, c: s.plant.engine.compression.__setitem__(c, v / 100.0)),
    FaultDef("chain", "Mechanical", "Timing chain stretched", SEVERITY, "cam/crank offset → P0016",
             "° crank", 2, 15, 9, 0, apply=_set("plant:cam_offset_deg")),
    FaultDef("vvt_stuck", "Mechanical", "VVT solenoid stuck", SEVERITY, "→ P0011/P0012, power loss",
             "° advance", 0, 35, 25, -1,
             apply=lambda s, v, c: setattr(s.plant, "vvt_stuck_deg", None if v < 0 else v)),
    # ---------------------------------------------------------------- cooling
    FaultDef("thermostat_open", "Cooling", "Thermostat stuck open", TOGGLE, "slow warm-up → P0128",
             apply=lambda s, v, c: setattr(s.plant.thermal, "thermostat_stuck", 1.0 if v else None)),
    FaultDef("thermostat_closed", "Cooling", "Thermostat stuck closed", TOGGLE, "overheats, fan on high",
             apply=lambda s, v, c: setattr(s.plant.thermal, "thermostat_stuck", 0.0 if v else None)),
    FaultDef("fan", "Cooling", "Cooling fan failed", TOGGLE, "overheats at idle; P0480 once the fan is commanded",
             apply=lambda s, v, c: setattr(s.plant.thermal, "fan_failed", bool(v))),
    # ---------------------------------------------------------------- exhaust
    FaultDef("catalyst", "Exhaust", "Catalyst degraded", SEVERITY, "downstream O2 follows upstream → P0420",
             "% storage left", 2, 60, 6, 100, apply=_set("plant:exhaust.cat_health", lambda v: v / 100.0)),
    FaultDef("exhaust_leak", "Exhaust", "Exhaust leak before B1S1", SEVERITY, "false lean, runs rich → P2195",
             "% dilution", 2, 30, 10, 0, apply=_set("plant:exhaust.pre_sensor_leak", lambda v: v / 100.0)),
    # ---------------------------------------------------------------- EVAP
    FaultDef("evap_leak", "EVAP", "EVAP leak", SEVERITY, "1.0 mm → P0442, 0.5 mm → P0456 (US)",
             "mm", 0.3, 2.0, 1.0, 0, apply=_set("plant:evap.leak_diameter_mm")),
    FaultDef("gas_cap", "EVAP", "Fuel cap loose", TOGGLE, "→ P0455",
             apply=_set("plant:evap.leak_diameter_mm", lambda v: 4.0 if v else 0.0)),
    FaultDef("vent", "EVAP", "Vent valve stuck open", TOGGLE, "cannot seal → P0446",
             apply=_set("plant:evap.vent_stuck_open", bool)),
    # ---------------------------------------------------------------- electrical
    FaultDef("battery", "Electrical", "Weak battery", SEVERITY, "slow crank, voltage dip; severe: no start",
             "%", 10, 100, 50, 0, apply=_set("plant:elec.weak_battery", lambda v: v / 100.0)),
    FaultDef("alternator", "Electrical", "Alternator failed", TOGGLE,
             "battery lamp at once; P0562 only once the battery drains below 11.8 V (about an hour)",
             apply=_set("plant:elec.alternator_failed", bool)),
    FaultDef("regulator", "Electrical", "Voltage regulator overcharging", TOGGLE, "→ P0563",
             apply=_set("plant:elec.regulator_v", lambda v: 15.9 if v else None)),
    # ---------------------------------------------------------------- sensors
    FaultDef("s_maf", "Sensors", "MAF sensor", SENSOR, "circuit → P0102/P0103, signal → P0101",
             channel="maf", modes=_CIRCUIT + (OFFSET, GAIN, STUCK, NOISY),
             amounts={OFFSET: ("g/s", -10, 10, -0.5, 1.0), GAIN: ("%", -50, 50, -30, 0.01),
                      NOISY: ("g/s", 0, 5, 0.3, 1.0), STUCK: ("", 0, 0, 0, 1.0)}),
    FaultDef("s_map", "Sensors", "MAP sensor", SENSOR, "circuit → P0107/P0108, implausible → P0106",
             channel="map", modes=_CIRCUIT + (OFFSET, STUCK, NOISY),
             amounts={OFFSET: ("kPa", -30, 30, 15, 1.0), NOISY: ("kPa", 0, 10, 1, 1.0), STUCK: ("", 0, 0, 0, 1.0)}),
    FaultDef("s_ect", "Sensors", "Coolant temperature sensor", SENSOR,
             "open → P0118 (reads -40 °C), short → P0117, stuck → P0116", channel="ect",
             modes=_CIRCUIT + (OFFSET, STUCK, SLOW, NOISY), amounts=_TEMP),
    FaultDef("s_iat", "Sensors", "Intake air temperature sensor", SENSOR, "circuit → P0112/P0113", channel="iat",
             modes=_CIRCUIT + (OFFSET, STUCK, SLOW, NOISY), amounts=_TEMP),
    FaultDef("s_tps_a", "Sensors", "Throttle position sensor A", SENSOR, "→ P0122/P0123/P2135, limp home",
             channel="tps_a", modes=_CIRCUIT + (OFFSET, GAIN, STUCK, NOISY), amounts=_PCT),
    FaultDef("s_tps_b", "Sensors", "Throttle position sensor B", SENSOR, "→ P0222/P0223/P2135, limp home",
             channel="tps_b", modes=_CIRCUIT + (OFFSET, GAIN, STUCK, NOISY), amounts=_PCT),
    FaultDef("s_app_d", "Sensors", "Pedal position sensor D", SENSOR, "→ P2122/P2123/P2138, reduced power",
             channel="app_d", modes=_CIRCUIT + (OFFSET, GAIN, STUCK), amounts=_PCT),
    FaultDef("s_app_e", "Sensors", "Pedal position sensor E", SENSOR, "→ P2127/P2128/P2138, reduced power",
             channel="app_e", modes=_CIRCUIT + (OFFSET, GAIN, STUCK), amounts=_PCT),
    FaultDef("s_wb", "Sensors", "Upstream O2 (wideband B1S1)", SENSOR,
             "open → P0130 + open loop, slow → P0133, stuck → P0134, offset → P2195/P2196", channel="wb",
             modes=(OPEN, OFFSET, STUCK, SLOW, NOISY),
             amounts={OFFSET: ("λ", -0.1, 0.1, 0.06, 1.0), SLOW: ("s", 0.2, 3.0, 1.0, 1.0),
                      NOISY: ("λ", 0, 0.1, 0.03, 1.0), STUCK: ("", 0, 0, 0, 1.0)}),
    FaultDef("s_nb", "Sensors", "Downstream O2 (narrowband B1S2)", SENSOR,
             "open → P0140, short → P0137/P0138, slow → P0139", channel="nb",
             modes=(OPEN, SHORT_GND, SHORT_V, STUCK, SLOW),
             amounts={SLOW: ("s", 0.5, 5.0, 2.0, 1.0), STUCK: ("", 0, 0, 0, 1.0)}),
    FaultDef("wb_heater", "Sensors", "B1S1 heater open", TOGGLE, "→ P0030 + P0135, open loop",
             apply=_set("sensors:wb_heater_failed", bool)),
    FaultDef("nb_heater", "Sensors", "B1S2 heater open", TOGGLE, "→ P0036 + P0141",
             apply=_set("sensors:nb_heater_failed", bool)),
    FaultDef("s_knock", "Sensors", "Knock sensor", SENSOR, "→ P0327, safety spark retard",
             channel="knock", modes=(OPEN, SHORT_GND)),
    FaultDef("s_ckp", "Sensors", "Crankshaft position sensor", SENSOR, "engine stops / no start → P0335",
             channel="ckp", modes=(OPEN,)),
    FaultDef("s_cmp", "Sensors", "Camshaft position sensor", SENSOR, "long crank, runs → P0340",
             channel="cmp", modes=(OPEN,)),
    FaultDef("s_tank", "Sensors", "EVAP tank pressure sensor", SENSOR, "→ P0452/P0453, EVAP test disabled",
             channel="tank", modes=_CIRCUIT + (OFFSET, STUCK),
             amounts={OFFSET: ("Pa", -1500, 1500, 800, 1.0), STUCK: ("", 0, 0, 0, 1.0)}),
    FaultDef("s_level", "Sensors", "Fuel level sensor", SENSOR, "stuck → P0461", channel="fuel_level",
             modes=_CIRCUIT + (STUCK, OFFSET), amounts={OFFSET: ("%", -40, 40, 20, 1.0), STUCK: ("", 0, 0, 0, 1.0)}),
    FaultDef("s_vss", "Sensors", "Vehicle speed signal", SENSOR, "→ P0500", channel="vss", modes=(OPEN,)),
    # ---------------------------------------------------------------- automatic gearbox (DESIGN §15.9)
    FaultDef("gear_slip", "Transmission", "Slipping clutch in a gear", SEVERITY,
             "engine flares in that gear, slow shift into it → P073n (n = gear), TCM requests MIL → P0700",
             "% grip lost", 20, 95, 85, 0, per_cylinder=True, index_name="Gear",
             index_labels=("1", "2", "3", "4", "5", "6"), needs="automatic", apply=_auto(_slip)),
    FaultDef("tcc_stuck_off", "Transmission", "Converter clutch stuck off", TOGGLE,
             "never locks: higher rpm and fluid temperature at cruise → P0741", needs="automatic",
             apply=_auto(lambda b, v, i: setattr(b, "tcc_stuck", "off" if v else None))),
    FaultDef("tcc_stuck_on", "Transmission", "Converter clutch stuck on", TOGGLE,
             "harsh engagement, the engine stalls when the car stops → P0742", needs="automatic",
             apply=_auto(lambda b, v, i: setattr(b, "tcc_stuck", "on" if v else None))),
    FaultDef("shift_solenoid", "Transmission", "Shift solenoid circuit open", TOGGLE,
             "limp home in 3rd, no lock-up → P0750/P0755/P0760/P0765 (A-D)", per_cylinder=True,
             index_name="Solenoid", index_labels=("A", "B", "C", "D"), needs="automatic",
             apply=lambda s, v, i: s.sensors.solenoid_failed.__setitem__(i, bool(v))),
    FaultDef("low_atf", "Transmission", "Low transmission fluid", SEVERITY,
             "slips in every gear, slow shifts, runs hot → P073x, P0218", "% low", 20, 80, 50, 0,
             needs="automatic", apply=_auto(lambda b, v, i: setattr(b, "low_fluid", v / 100.0))),
    FaultDef("s_tss", "Transmission", "Input (turbine) speed sensor", SENSOR, "→ P0715, limp home in 3rd",
             channel="tss", modes=(OPEN,), needs="automatic"),
    FaultDef("s_oss", "Transmission", "Output speed sensor", SENSOR, "→ P0720, limp home in 3rd",
             channel="oss", modes=(OPEN,), needs="automatic"),
    FaultDef("s_tft", "Transmission", "Transmission fluid temperature sensor", SENSOR,
             "open → P0713, short → P0712, offset → P0711 after ~10 min driving (reads far below the coolant)",
             channel="tft",
             modes=_CIRCUIT + (OFFSET,), amounts={OFFSET: ("°C", -60, 60, -50, 1.0)}, needs="automatic"),
    FaultDef("s_range", "Transmission", "Range (selector) switch", SENSOR, "invalid code → P0705, limp home",
             channel="range", modes=(OPEN,), needs="automatic"),
]

# Faults only the petrol engine has the parts for (spark, throttle, port injection, EVAP, three-way catalyst)
_PETROL_ONLY = {"vacuum_leak", "pcv_hose", "throttle_deposit", "throttle_stuck", "fuel_pressure", "fuel_pump",
                "injector_clogged", "injector_leak", "injector_open", "purge_open", "purge_closed", "bad_fuel", "coil",
                "plug", "chain", "vvt_stuck", "catalyst", "exhaust_leak", "evap_leak", "gas_cap", "vent", "s_map",
                "s_tps_a", "s_tps_b", "s_nb", "nb_heater", "s_knock", "s_tank"}
FAULTS = [replace(f, family="petrol") if f.key in _PETROL_ONLY else f for f in FAULTS]
_ON_DIESEL = {
    "dirty_maf": "under-reads at load: the smoke limiter allows less fuel, less power → P0101 (EGR shut)",
    "compression": "rough idle the cylinder balance learns out; severe → P0263-P0272, cold-start misfire → P030x",
    "random_misfire": "misfire seen at idle → P0300",
    "s_maf": "circuit → P0102/P0103 (EGR off, boost from the model), signal → P0101 (EGR shut)",
    "s_wb": "open → P0130, slow or stuck → P0133 (fuel-cut free-air test)",
    "wb_heater": "→ P0030",
    "battery": "slow crank, the glow plugs share the battery; severe: no start",
    "thermostat_open": "slow warm-up (a diesel warms slowly anyway) → P0128",
}
FAULTS = [replace(f, expected_diesel=_ON_DIESEL[f.key]) if f.key in _ON_DIESEL else f for f in FAULTS]


# ---------------------------------------------------------------- diesel (DESIGN §17.8)
def _diesel(fn):
    """Apply only on the diesel: fn(sim, value, index)."""

    def apply(sim: "Simulator", v: float, idx: int) -> None:
        if getattr(sim, "family", "petrol") == "diesel":
            fn(sim, v, idx)

    return apply


def _metering_circuit(s: "Simulator", v: float, i: int) -> None:
    s.sensors.metering_circuit_failed = bool(v)
    s.plant.rail.metering_stuck = 1.0 if v else None  # normally-open valve: unpowered it lets everything through


def _vgt_circuit(s: "Simulator", v: float, i: int) -> None:
    s.sensors.vgt_circuit_failed = bool(v)
    s.plant.air.vgt_stuck = 0.0 if v else None  # unpowered actuator: vanes spring open


def _egr_circuit(s: "Simulator", v: float, i: int) -> None:
    s.sensors.egr_circuit_failed = bool(v)
    s.plant.air.egr_stuck = 0.0 if v else None  # spring-closed valve


_EGT = {OFFSET: ("°C", -150, 150, -80, 1.0), STUCK: ("", 0, 0, 0, 1.0)}
D = "diesel"
FAULTS += [
    FaultDef("boost_leak", "Air", "Boost leak (charge pipe)", SEVERITY,
             "the MAF counts the air that escapes, so EGR seems not to flow → P0401; the VGT closes to make up the "
             "boost, a big leak (25 mm+) beats it → P0299",
             "mm hole", 5, 30, 20, 0, family=D,
             apply=_diesel(lambda s, v, c: setattr(s.plant.air, "boost_leak_cda_m2", _hole_cda(v)))),
    FaultDef("vgt_open", "Turbo", "VGT vanes stuck open", TOGGLE,
             "no boost at low speed, lazy pull-away → P0299, P2563", family=D,
             apply=_diesel(lambda s, v, c: setattr(s.plant.air, "vgt_stuck", 0.05 if v else None))),
    FaultDef("vgt_closed", "Turbo", "VGT vanes stuck closed", TOGGLE,
             "overboost at speed, reduced power → P0234, P2563", family=D,
             apply=_diesel(lambda s, v, c: setattr(s.plant.air, "vgt_stuck", 0.95 if v else None))),
    FaultDef("vgt_sticky", "Turbo", "VGT vanes sooted (sticking)", SEVERITY,
             "slow, hesitant boost response → P2563 (vanes lag the command), P2263", "% stiction", 20, 100, 80, 0, family=D,
             apply=_diesel(lambda s, v, c: setattr(s.plant.air, "vgt_sticky", v / 100.0))),
    FaultDef("vgt_circuit", "Turbo", "VGT actuator circuit open", TOGGLE, "vanes spring open → P0045, P0299",
             family=D, apply=_diesel(_vgt_circuit)),
    FaultDef("hp_pump", "Fuel", "Weak high-pressure pump", SEVERITY,
             "long cranking, rail pressure falls away at full load → P0087, reduced power", "% of nominal",
             20, 90, 40, 100, family=D,
             apply=_diesel(lambda s, v, c: setattr(s.plant.rail, "pump_health", v / 100.0))),
    FaultDef("injector_leakback", "Fuel", "Injector leak-back (return flow)", SEVERITY,
             "the pump must make up the loss: hard hot start; the overrun rail-decay test sees it → P0093, at worst P0087",
             "% worn", 20, 100, 60, 0, per_cylinder=True, family=D,
             apply=_diesel(lambda s, v, c: s.plant.rail.injector_leak.__setitem__(c, v / 100.0))),
    FaultDef("injector_flow", "Fuel", "Injector delivering wrong quantity", SEVERITY,
             "rough idle the balance learns out; at its limit → P0263/P0266/P0269/P0272", "% of commanded",
             30, 150, 45, 100, per_cylinder=True, family=D,
             apply=_diesel(lambda s, v, c: s.plant.injector_flow.__setitem__(c, v / 100.0))),
    FaultDef("metering_stuck", "Fuel", "Inlet metering valve stuck open", TOGGLE,
             "the pump delivers everything: rail pressure too high, the PCV spills → P0088", family=D,
             apply=_diesel(lambda s, v, c: setattr(s.plant.rail, "metering_stuck", 1.0 if v else None))),
    FaultDef("metering_circuit", "Fuel", "Inlet metering valve circuit open", TOGGLE, "→ P0001, then P0088",
             family=D, apply=_diesel(_metering_circuit)),
    FaultDef("glow_plug", "Glow plugs", "Glow plug open circuit", TOGGLE,
             "that cylinder misfires on a cold start until warm, the module reports it → P0671-P0674",
             per_cylinder=True, family=D,
             apply=_diesel(lambda s, v, c: s.plant.glow.failed.__setitem__(c, bool(v)))),
    FaultDef("glow_module", "Glow plugs", "Glow-plug module failed", TOGGLE,
             "no glow at all: long crank when cool, no start in frost → P0380", family=D,
             apply=_diesel(lambda s, v, c: setattr(s.plant.glow, "module_failed", bool(v)))),
    FaultDef("egr_open", "EGR", "EGR valve stuck open", TOGGLE,
             "low MAF, smoke and soot under load, rough idle → P0402", family=D,
             apply=_diesel(lambda s, v, c: setattr(s.plant.air, "egr_stuck", 0.6 if v else None))),
    FaultDef("egr_closed", "EGR", "EGR valve stuck closed (sooted)", TOGGLE,
             "no EGR: MAF stays high when it should fall → P0401", family=D,
             apply=_diesel(lambda s, v, c: setattr(s.plant.air, "egr_stuck", 0.0 if v else None))),
    FaultDef("egr_circuit", "EGR", "EGR actuator circuit open", TOGGLE, "→ P0403, then P0401",
             family=D, apply=_diesel(_egr_circuit)),
    FaultDef("doc", "Exhaust", "Oxidation catalyst degraded", SEVERITY,
             "post-injection no longer heats it: P0420 in its test, regenerations struggle", "% activity",
             0, 60, 10, 100, family=D,
             apply=_diesel(lambda s, v, c: setattr(s.plant.exhaust, "doc_health", v / 100.0))),
    FaultDef("dpf_ash", "Exhaust", "DPF blocked with ash", SEVERITY,
             "high differential pressure that no regeneration clears: regenerates over and over → P2459, P2463",
             "g ash", 10, 70, 50, 2, family=D,
             apply=_diesel(lambda s, v, c: setattr(s.plant.exhaust, "ash_g", v))),
    FaultDef("dpf_cracked", "Exhaust", "DPF cracked / removed", TOGGLE,
             "almost no differential pressure, soot passes straight through → P2002", family=D,
             apply=_diesel(lambda s, v, c: setattr(s.plant.exhaust, "dpf_cracked", bool(v)))),
    FaultDef("dpf_pipe_off", "Exhaust", "DPF pressure pipe off", TOGGLE,
             "the sensor reads no pressure however much flows → P2453; the soot model carries on alone", family=D,
             apply=_diesel(lambda s, v, c: setattr(s.sensors, "dpf_pipe_off", bool(v)))),
    FaultDef("dpf_pipe_blocked", "Exhaust", "DPF pressure pipe blocked", TOGGLE,
             "the reading freezes: wrong soot estimate; with the engine stopped it is not zero → P2453", family=D,
             apply=_diesel(lambda s, v, c: setattr(s.sensors, "dpf_pipe_blocked", bool(v)))),
    FaultDef("s_boost", "Sensors", "Boost pressure sensor", SENSOR,
             "circuit → P0237/P0238 (VGT to its safe position, reduced power), offset → P0236 (key on, engine off)",
             channel="boost", modes=_CIRCUIT + (OFFSET, STUCK),
             amounts={OFFSET: ("kPa", -50, 50, 25, 1.0), STUCK: ("", 0, 0, 0, 1.0)}, family=D),
    FaultDef("s_rail", "Sensors", "Rail pressure sensor", SENSOR,
             "circuit → P0192/P0193 (open-loop metering, reduced power), offset → P0191 (after a stop) or P0087/P0088",
             channel="rail", modes=_CIRCUIT + (OFFSET,), amounts={OFFSET: ("bar", -300, 300, 150, 1.0)}, family=D),
    FaultDef("s_dpf_dp", "Sensors", "DPF differential pressure sensor", SENSOR,
             "circuit → P2454/P2455, offset → P2453 (engine stopped)", channel="dpf_dp",
             modes=_CIRCUIT + (OFFSET,), amounts={OFFSET: ("kPa", -10, 10, 4, 1.0)}, family=D),
    FaultDef("s_egt1", "Sensors", "Exhaust temperature sensor 1 (before turbo)", SENSOR, "→ P0545/P0546",
             channel="egt1", modes=_CIRCUIT + (OFFSET, STUCK), amounts=_EGT, family=D),
    FaultDef("s_egt2", "Sensors", "Exhaust temperature sensor 2 (before DOC)", SENSOR, "→ P2032/P2033",
             channel="egt2", modes=_CIRCUIT + (OFFSET, STUCK), amounts=_EGT, family=D),
    FaultDef("s_egt3", "Sensors", "Exhaust temperature sensor 3 (before DPF)", SENSOR,
             "→ P242C/P242D; offset: the regeneration aims at the wrong temperature", channel="egt3",
             modes=_CIRCUIT + (OFFSET, STUCK), amounts=_EGT, family=D),
    FaultDef("s_fuel_temp", "Sensors", "Fuel temperature sensor", SENSOR, "→ P0182/P0183", channel="fuel_temp",
             modes=_CIRCUIT + (OFFSET,), amounts=_TEMP, family=D),
    FaultDef("s_charge", "Sensors", "Charge air temperature sensor", SENSOR, "→ P0097/P0098", channel="charge",
             modes=_CIRCUIT + (OFFSET,), amounts=_TEMP, family=D),
    FaultDef("s_egr_pos", "Sensors", "EGR position sensor", SENSOR, "→ P0405/P0406", channel="egr_pos",
             modes=_CIRCUIT, family=D),
]


# ---------------------------------------------------------------- hybrid (DESIGN §18.7)
NOT_ON_HYBRID = {"alternator", "regulator"}  # a hybrid has no alternator: the DC-DC converter fault replaces them
def _hybrid(fn):
    """Apply only on a hybrid: fn(sim, value, index)."""

    def apply(sim: "Simulator", v: float, idx: int) -> None:
        if getattr(sim, "family", "petrol") == "hybrid":
            fn(sim, v, idx)

    return apply


def _module_drift(s: "Simulator", v: float, i: int) -> None:
    s.plant.battery.module_soc_offset[i] = -v / 100.0


H = "hybrid"
FAULTS += [
    FaultDef("hv_isolation", "Hybrid", "HV insulation fault", SEVERITY,
             "insulation to the body too low: READY refused, the contactors stay open → P0AA6", "kΩ", 5, 300, 40,
             5000, family=H,
             apply=_hybrid(lambda s, v, c: setattr(s.plant.battery, "insulation_kohm", v))),
    FaultDef("hvil", "Hybrid", "HV interlock (HVIL) open", TOGGLE,
             "a connector or cover of the HV system is open: READY refused → P0A0A", family=H,
             apply=_hybrid(lambda s, v, c: setattr(s.plant.battery, "hvil_open", bool(v)))),
    FaultDef("batt_module", "Hybrid", "Battery module drifting", SEVERITY,
             "one module's charge differs from the others: voltage spread between modules → P0A80", "% charge",
             3, 30, 12, 0, per_cylinder=True, index_name="Module", family=H, apply=_hybrid(_module_drift)),
    FaultDef("batt_aged", "Hybrid", "Battery pack worn", SEVERITY,
             "more internal resistance, less capacity: power limited, state of health falls → P0A7F", "% worn",
             20, 100, 80, 0, family=H,
             apply=_hybrid(lambda s, v, c: setattr(s.plant.battery, "age", v / 100.0))),
    FaultDef("batt_fan", "Hybrid", "Battery cooling fan failed", TOGGLE,
             "found by the fan's self-test at READY → P0A81; under hard use the pack runs hot (P0A7E)", family=H,
             apply=_hybrid(lambda s, v, c: setattr(s.plant.battery, "fan_failed", bool(v)))),
    FaultDef("mg2_resolver", "Hybrid", "Traction motor (MG2) position sensor", TOGGLE,
             "the inverter cannot drive MG2: the car will not move → P0A3F", family=H,
             apply=_hybrid(lambda s, v, c: setattr(s.plant.mg2, "resolver_failed", bool(v)))),
    FaultDef("mg1_resolver", "Hybrid", "Generator (MG1) position sensor", TOGGLE,
             "MG1 cannot start or hold the engine: electric-only limp home → P0A4B", family=H,
             apply=_hybrid(lambda s, v, c: setattr(s.plant.mg1, "resolver_failed", bool(v)))),
    FaultDef("inverter_pump", "Hybrid", "Inverter coolant pump failed", TOGGLE,
             "the pump's speed signal is missing → P0A93; under load the inverter overheats (P0A78), power falls",
             family=H, apply=_hybrid(lambda s, v, c: setattr(s.plant, "inverter_pump_failed", bool(v)))),
    FaultDef("dcdc", "Hybrid", "DC-DC converter failed", TOGGLE,
             "the 12 V battery is no longer charged → P0A94; it runs down", family=H,
             apply=_hybrid(lambda s, v, c: setattr(s.plant, "dcdc_failed", bool(v)))),
    FaultDef("charger", "Hybrid", "On-board charger failed", TOGGLE,
             "plug-in: plugged in, but no charge flows → P0D27", family=H, needs="plugin",
             apply=_hybrid(lambda s, v, c: setattr(s.plant, "charger_failed", bool(v)))),
    FaultDef("pilot", "Hybrid", "Charge point pilot signal missing", TOGGLE,
             "plug-in: the plug is in, but the charge point never signals: no charging → P0CF4", family=H,
             needs="plugin", apply=_hybrid(lambda s, v, c: setattr(s.plant, "pilot_fault", bool(v)))),
    FaultDef("s_batt_temp", "Sensors", "Hybrid battery temperature sensor", SENSOR,
             "circuit → P0A9D/P0A9E; offset → P0A9C (sensors disagree)", channel="batt_temp1",
             modes=_CIRCUIT + (OFFSET,), amounts={OFFSET: ("°C", -40, 40, 25, 1.0)}, family=H),
    FaultDef("s_batt_current", "Sensors", "Hybrid battery current sensor", SENSOR,
             "open → P0ABF (the pack's voltage moves but the sensor reads nothing)", channel="batt_current",
             modes=(OPEN,), family=H),
]


def applies(d: FaultDef, family: str, gearbox: str, plug_in: bool = False) -> bool:
    """Whether a fault exists on this car (engine family, gearbox, plug-in). The hybrid's engine is the petrol
    engine, so the petrol faults apply to it too."""
    fam_ok = not d.family or d.family == family or (d.family == "petrol" and family == "hybrid")
    if family == "hybrid" and d.key in NOT_ON_HYBRID:
        return False
    needs_ok = (d.needs != "automatic" or gearbox == "automatic") and (d.needs != "plugin" or plug_in)
    return fam_ok and needs_ok


BY_KEY = {f.key: f for f in FAULTS}
GROUPS = list(dict.fromkeys(f.group for f in FAULTS))
