# SPDX-License-Identifier: GPL-3.0-or-later
"""Selectable engine: the 1.6 L and the 2.0 L, each with its own ECU calibration (DESIGN §16, M9)."""

import statistics

import pytest

from ecusim.calib.engines import ENGINES, ecu_calibration, engine_spec
from ecusim.driving import ScriptedDriver
from ecusim.ecu import cal as cal_module
from ecusim.obd.vehicle_info import VehicleInfo, default_vin, vin_is_valid
from ecusim.persistence import StateStore, capture
from ecusim.sim import Simulator


def warm(engine: str, gearbox: str = "manual", ambient_c: float = 20.0) -> Simulator:
    sim = Simulator(ambient_c=ambient_c, seed=3, gearbox=gearbox, engine=engine)
    sim.plant.set_warm()
    sim.sensors = type(sim.sensors)(sim.rng)
    assert sim.start_engine() > 0
    return sim


def codes(sim: Simulator) -> set[str]:
    return set(sim.ecu.diag.dtc.records)


# ---------------------------------------------------------------- calibration as data
def test_the_1_6_calibration_is_the_module():
    c = ecu_calibration("1.6")
    for name in dir(cal_module):
        if name.isupper():
            assert getattr(c, name) is getattr(cal_module, name)
    assert engine_spec("1.6").displacement_m3 == 1.598e-3


def test_variants_differ_only_where_listed():
    c16, c20 = vars(ecu_calibration("1.6")), vars(ecu_calibration("2.0"))
    assert set(c16) == set(c20)
    differ = {n for n in c16 if c16[n] is not c20[n] and c16[n] != c20[n]}
    assert {"DISPLACEMENT_M3", "INJ_FLOW_MG_MS", "REF_TORQUE_NM", "REV_LIMIT_CUT"} <= differ
    assert "IDLE_BASE_RPM" not in differ and "TRIM_LIMIT" not in differ
    with pytest.raises(KeyError):
        cal_module.calibration({"NOT_A_CALIBRATION": 1})
    with pytest.raises(ValueError):
        Simulator(engine="3.0")


def test_two_engines_in_one_process():
    a, b = Simulator(engine="1.6"), Simulator(engine="2.0")
    assert a.ecu.cal.DISPLACEMENT_M3 == 1.598e-3 and b.ecu.cal.DISPLACEMENT_M3 == 1.999e-3
    assert a.ecu.fuel.cal is a.ecu.cal and b.ecu.air.cal is b.ecu.cal
    assert b.plant.spec.displacement_m3 == 1.999e-3 and b.plant.vehicle.spec.clutch_max_nm == 300.0


# ---------------------------------------------------------------- the 2.0 on the road
def test_2_0_idles_and_trims_settle():
    sim = warm("2.0")
    sim.run(40.0)
    rows = []
    for _ in range(500):
        sim.step()
        rows.append(sim.snapshot())
    assert 700 <= statistics.fmean(r["rpm"] for r in rows) <= 800
    assert abs(statistics.fmean(r["stft_pct"] for r in rows)) < 5.0
    assert not codes(sim)


def wot_pull_in_third(sim: Simulator) -> dict[int, float]:
    d = ScriptedDriver(sim)
    d.launch(1, 0.3, 2.0)
    d.accelerate_until(0.6, rpm=3000)
    d.shift(2, pedal_after=0.6)
    d.accelerate_until(0.6, rpm=2500, timeout=20)
    d.shift(3, pedal_after=1.0)
    curve: dict[int, list[float]] = {}
    t0 = sim.t
    while sim.plant.engine.rpm < 6400 and sim.t - t0 < 40:
        sim.step()
        curve.setdefault(int(sim.plant.engine.rpm / 250) * 250, []).append(sim.plant.engine.torque_brake)
    return {k: statistics.fmean(v) for k, v in curve.items()}


def test_2_0_full_load_torque():
    t20 = wot_pull_in_third(warm("2.0"))
    t16 = wot_pull_in_third(warm("1.6"))
    assert 190.0 <= max(t20.values()) <= 202.0
    assert 150.0 <= max(t16.values()) <= 165.0  # the reference engine is unchanged
    assert all(t20[k] > 1.15 * t16[k] for k in (2000, 3000, 4000, 5000))


def test_2_0_rev_limiter_and_cold_full_throttle_maf():
    sim = Simulator(ambient_c=-20.0, seed=3, engine="2.0")
    assert sim.start_engine() > 0
    sim.run(30.0)
    d = ScriptedDriver(sim)
    d.launch(1, 0.5, 2.0)
    d.accelerate_until(0.6, rpm=3000)
    d.shift(2, pedal_after=1.0)
    vmax = rpm_max = 0.0
    for _ in range(1500):  # into the limiter in 2nd
        sim.step()
        vmax = max(vmax, sim.readings.maf_v)
        rpm_max = max(rpm_max, sim.plant.engine.rpm)
    assert 6300 < rpm_max < 6600  # 2.0: cut at 6,500 (the 1.6 at 6,700)
    assert 4.2 < vmax < 4.7  # the 1.6's MAF still fits, under its 4.8 V circuit-high limit
    assert not codes(sim)


def test_2_0_automatic_stall_test_and_creep():
    sim = warm("2.0", "automatic")
    sim.driver.brake = 1.0
    sim.run(0.3)
    sim.driver.selector = "D"
    sim.run(1.0)
    sim.driver.pedal = 1.0
    sim.run(3.0)
    assert 2250 < sim.snapshot()["rpm"] < 2600 and sim.snapshot()["kmh"] == 0.0  # converter matched to the engine
    sim.driver.pedal = 0.0
    sim.run(2.0)
    assert 650 < sim.snapshot()["rpm"] < 900
    sim.driver.brake = 0.0
    sim.run(6.0)
    assert 3.0 < sim.snapshot()["kmh"] < 9.0


def zero_to_100_auto(engine: str) -> float:
    sim = warm(engine, "automatic")
    sim.driver.brake = 1.0
    sim.run(0.3)
    sim.driver.selector = "D"
    sim.run(1.0)
    sim.driver.brake = 0.0
    sim.driver.pedal = 1.0
    t0 = sim.t
    while sim.snapshot()["kmh"] < 100.0 and sim.t - t0 < 40.0:
        sim.step()
    assert not codes(sim) and not sim.tcm.dtc.records
    return sim.t - t0


def test_2_0_is_quicker():
    assert zero_to_100_auto("2.0") < zero_to_100_auto("1.6") - 0.8


# ---------------------------------------------------------------- identity and memory
def test_identity_follows_the_engine():
    info = VehicleInfo()
    cvn16 = info.cvn_bytes
    assert info.calid == "SIM16DOHC-E0101" and info.vin == default_vin("1.6")
    info.fit_engine("2.0")
    assert info.calid == "SIM20DOHC-E0101" and info.vin[5:7] == "20" and vin_is_valid(info.vin)
    assert info.cvn_bytes != cvn16
    own = VehicleInfo(vin="WVWZZZ1KZAW000001", calid="MYCAL")
    own.fit_engine("2.0")
    assert own.vin == "WVWZZZ1KZAW000001" and own.calid == "MYCAL"  # the user's own values stay


def test_pid_63_reports_the_engine_reference_torque():
    for engine, nm in (("1.6", 158.0), ("2.0", 196.0)):
        sim = warm(engine)
        assert sim.ecu.obd_values()["ref_torque_nm"] == pytest.approx(nm)


def test_learned_values_stay_with_their_engine():
    sim = warm("1.6")
    sim.ecu.fuel.ltft = [0.08, 0.08, 0.08, 0.08]
    sim.ecu.diag.dtc.report("P0171", True)
    kam, nvm = capture(sim, VehicleInfo())
    same = StateStore.build_sim(kam, nvm, engine="1.6")
    assert same.ecu.fuel.ltft[0] == pytest.approx(0.08) and "P0171" in same.ecu.diag.dtc.records
    other = StateStore.build_sim(kam, nvm, engine="2.0")  # another engine fitted: the ECM starts empty
    assert other.engine == "2.0" and other.ecu.fuel.ltft[0] == 0.0 and not other.ecu.diag.dtc.records
    assert other.plant.vehicle.odometer_m == sim.plant.vehicle.odometer_m


@pytest.mark.parametrize("engine", ENGINES)
def test_every_engine_builds_with_both_gearboxes(engine):
    for gearbox in ("manual", "automatic"):
        sim = Simulator(engine=engine, gearbox=gearbox)
        sim.run(0.5)
        assert sim.engine == engine
