# SPDX-License-Identifier: GPL-3.0-or-later
"""Power-split hybrid and plug-in hybrid (DESIGN §18, M11): READY, electric driving, engine start/stop,
regeneration, battery limits, charging, hybrid faults, the HCM and BMS on the bus."""

import statistics

import pytest

from ecusim.obd.datasource import diag_snapshot, module_snapshot
from ecusim.obd.pids import MODE01
from ecusim.obd.server import ObdServer, hybrid_module_server
from ecusim.obd.vehicle_info import BmsInfo, HcmInfo, VehicleInfo
from ecusim.sim import Simulator


def ready(engine: str = "2.0h", setup=None, warm: bool = True) -> Simulator:
    sim = Simulator(ambient_c=20.0, seed=3, engine=engine)
    if warm:
        sim.plant.set_warm()
        sim.sensors = type(sim.sensors)(sim.rng)
    if setup:
        setup(sim)
    sim.start_engine()
    return sim


def into_d(sim: Simulator) -> None:
    sim.driver.brake = 0.5
    sim.run(0.3)
    sim.driver.selector = "D"
    sim.run(0.5)
    sim.driver.brake = 0.0


def codes(sim: Simulator) -> set[str]:
    return set(sim.ecu.diag.dtc.records) | set(sim.hcm.dtc.records) | set(sim.bms.dtc.records)


# ---------------------------------------------------------------- READY
def test_ready_needs_the_brake_and_the_engine_stays_off():
    sim = Simulator(engine="2.0h")
    sim.driver.key = "on"
    sim.run(0.5)
    sim.driver.key = "start"  # no brake
    sim.run(1.0)
    assert not sim.hcm.ready and sim.snapshot()["ready_refused"] == 1.0
    sim.driver.key = "on"
    assert sim.start_engine() > 0.0  # with the brake (start_engine presses it)
    sim.run(5.0)
    assert sim.hcm.ready and sim.plant.engine.rpm == 0.0 and sim.ecu.mode == "koeo"
    assert sim.plant.elec.bus_v > 13.5  # the DC-DC converter charges the 12 V battery


# ---------------------------------------------------------------- driving
def test_electric_pull_away_then_the_engine_starts_and_stops():
    sim = ready()
    into_d(sim)
    sim.driver.pedal = 0.2
    rpm_max = 0.0
    for _ in range(800):  # 8 s of gentle pull-away: electric only
        sim.step()
        rpm_max = max(rpm_max, sim.plant.engine.rpm)
    assert rpm_max == 0.0 and sim.snapshot()["kmh"] > 15.0
    sim.driver.pedal = 0.6  # more power than the battery should give alone: the engine starts
    sim.run(6.0)
    assert sim.ecu.mode == "run" and sim.hcm.engine_on
    steady = []
    for _ in range(300):
        sim.step()
        steady.append(abs(sim.plant.engine.rpm - sim.hcm.n_target))
    assert statistics.fmean(steady) < 300.0  # MG1 holds the engine on its efficiency line
    sim.driver.pedal = 0.0
    sim.driver.brake = 0.3
    sim.run(15.0)
    assert sim.plant.engine.rpm == 0.0 and sim.snapshot()["kmh"] < 0.5
    assert not codes(sim)


def test_regenerative_braking_charges_the_battery():
    sim = ready()
    into_d(sim)
    sim.driver.pedal = 0.5
    sim.run(12.0)
    sim.driver.pedal = 0.0
    sim.driver.brake = 0.25
    seen_regen, soc0 = False, sim.bms.soc
    for _ in range(400):
        sim.step()
        s = sim.snapshot()
        if s["kmh"] > 20.0 and s["batt_kw"] < -5.0 and s["friction_share"] < 90.0:
            seen_regen = True
    assert seen_regen and sim.bms.soc > soc0


@pytest.mark.parametrize("engine,lo,hi", [("2.0h", 8.5, 11.0), ("2.0p", 7.0, 9.5)])
def test_full_throttle_within_the_battery_limit(engine, lo, hi):
    sim = ready(engine)
    into_d(sim)
    sim.driver.pedal = 1.0
    t0, p_max = sim.t, 0.0
    while sim.snapshot()["kmh"] < 100.0 and sim.t - t0 < 20.0:
        sim.step()
        p_max = max(p_max, sim.snapshot()["batt_kw"])
    assert lo < sim.t - t0 < hi
    assert p_max <= sim.bms.cal.p_discharge_kw * 1.05
    assert not codes(sim)


def test_charge_sustaining_keeps_the_battery_in_its_window():
    sim = ready()
    into_d(sim)
    socs = []
    for lap in range(3):
        for pedal, secs in ((0.4, 15), (0.22, 40), (0.0, 10), (0.5, 10), (0.18, 40)):
            sim.driver.pedal = pedal
            for _ in range(secs):
                sim.run(1.0)
                socs.append(sim.bms.soc)
    assert 0.40 < min(socs) and max(socs) < 0.70


# ---------------------------------------------------------------- plug-in
def test_plug_in_drives_electric_and_charges_when_switched_off():
    sim = ready("2.0p")
    into_d(sim)
    sim.driver.pedal = 0.3
    sim.run(40.0)
    assert sim.snapshot()["kmh"] > 60.0 and sim.plant.engine.rpm == 0.0  # charge-depleting: electric
    sim.driver.pedal = 0.0
    sim.driver.brake = 0.4
    sim.run(20.0)
    sim.driver.selector = "P"
    sim.driver.key = "off"
    sim.plant.battery.soc = sim.bms.soc = 0.40  # well below full: no taper
    sim.plant.plug_connected = True
    sim.plant.charger_kw = 6.6
    soc0 = sim.plant.battery.soc
    sim.run(600.0)  # ten minutes at 6.6 kW: about 1 kWh into 14 kWh
    assert sim.plant.battery.soc - soc0 == pytest.approx(6.6 * 0.9 / 6 / sim.plant.hybrid.capacity_kwh, rel=0.2)
    sim.driver.key = "on"
    sim.run(0.5)
    sim.driver.brake = 0.5
    sim.driver.key = "start"
    sim.run(1.0)
    assert not sim.hcm.ready and sim.hcm.refused == "plugged"  # drive-away interlock


# ---------------------------------------------------------------- faults
def test_isolation_fault_refuses_ready():
    sim = ready(setup=lambda s: setattr(s.plant.battery, "insulation_kohm", 40.0))
    assert not sim.hcm.ready and "P0AA6" in sim.bms.dtc.records


def test_engine_that_will_not_start_sets_p0a0f_and_limps_electric():
    sim = ready(setup=lambda s: setattr(s.plant, "fuel_pressure_factor", 0.0))
    into_d(sim)
    sim.driver.pedal = 0.7
    sim.run(15.0)
    assert "P0A0F" in sim.hcm.dtc.records and sim.hcm.engine_failed and sim.snapshot()["kmh"] > 20.0


def test_motor_position_sensor_stops_the_car():
    sim = ready(setup=lambda s: setattr(s.plant.mg2, "resolver_failed", True))
    into_d(sim)
    sim.driver.pedal = 0.5
    sim.run(5.0)
    assert "P0A3F" in sim.hcm.dtc.records and sim.snapshot()["kmh"] < 1.0


def test_module_drift_and_a_worn_pack():
    sim = ready(setup=lambda s: s.plant.battery.module_soc_offset.__setitem__(1, -0.15))
    into_d(sim)
    sim.driver.pedal = 0.3
    sim.run(40.0)
    assert "P0A80" in sim.bms.dtc.records
    sim = ready(setup=lambda s: setattr(s.plant.battery, "age", 0.8))
    into_d(sim)
    for pedal in (0.8, 0.0, 0.8, 0.0, 0.8, 0.0):
        sim.driver.pedal = pedal
        sim.driver.brake = 0.0 if pedal else 0.3
        sim.run(12.0)
    assert sim.bms.soh < 0.6 and "P0A7F" in sim.bms.dtc.records


# ---------------------------------------------------------------- OBD: three modules
def test_three_modules_answer():
    sim = ready()
    sim.run(2.0)
    ecm = ObdServer(lambda: diag_snapshot(sim), VehicleInfo(engine="2.0h"))
    hcm = hybrid_module_server(lambda: module_snapshot(sim, "HCM"), HcmInfo(), {0x0D})
    bms = hybrid_module_server(lambda: module_snapshot(sim, "BMS"), BmsInfo(), {0x5B})
    assert MODE01[0x51].decode(ecm.handle(b"\x01\x51", False)[2:]) == 17  # hybrid gasoline
    assert ecm.handle(b"\x01\x5b", False)[0] == 0x7F  # the pack's life is the BMS's PID
    assert MODE01[0x5B].decode(bms.handle(b"\x01\x5b", False)[2:]) == pytest.approx(100.0, abs=1.0)
    assert hcm.handle(b"\x09\x0a", False)[3:7] == b"HCM\x00"
    assert bms.handle(b"\x09\x0a", False)[3:7] == b"BECM"
    petrol = Simulator()
    assert module_snapshot(petrol, "HCM") is None and module_snapshot(petrol, "BMS") is None


def test_readiness_needs_the_engine_or_inspection_mode():
    sim = ready("2.0p")
    sim.ecu.inspection = True  # the engine keeps running whatever the battery could do
    into_d(sim)
    sim.driver.pedal = 0.25
    sim.run(30.0)
    assert sim.ecu.mode == "run" and sim.hcm.engine_on


def test_the_ecvt_belongs_to_the_hybrids():
    assert Simulator(engine="2.0h", gearbox="ecvt").gearbox == "ecvt"
    assert Simulator(engine="2.0p", gearbox="automatic").gearbox == "ecvt"
    with pytest.raises(ValueError):
        Simulator(engine="1.6", gearbox="ecvt")
