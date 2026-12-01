# SPDX-License-Identifier: GPL-3.0-or-later
"""1.6 L common-rail turbo diesel (DESIGN §17, M10): starts and glow plugs, idle, full load and boost, EGR,
rail pressure, the automatic, DPF regeneration, generic OBD of a compression-ignition engine."""

import statistics

import pytest

from ecusim.driving import ScriptedDriver
from ecusim.obd.datasource import diag_snapshot
from ecusim.obd.pids import MODE01, decode_bitmap
from ecusim.obd.server import ObdServer
from ecusim.obd.vehicle_info import VehicleInfo
from ecusim.persistence import StateStore, capture
from ecusim.sim import Simulator

D = "1.6d"


def warm(gearbox: str = "manual", seed: int = 3) -> Simulator:
    sim = Simulator(ambient_c=20.0, seed=seed, gearbox=gearbox, engine=D)
    sim.plant.set_warm()
    sim.sensors = type(sim.sensors)(sim.rng)
    assert sim.start_engine() > 0
    return sim


def codes(sim: Simulator) -> set[str]:
    return set(sim.ecu.diag.dtc.records)


def cold_start(ambient: float, dead_plug: int | None = None, module_failed: bool = False):
    sim = Simulator(ambient_c=ambient, seed=3, engine=D)
    if dead_plug is not None:
        sim.plant.glow.failed[dead_plug] = True
    sim.plant.glow.module_failed = module_failed
    sim.driver.key = "on"
    sim.run(0.2)
    preglow = sim.ecu.preglow_s
    while sim.ecu.glow_lamp:  # wait for the glow-plug lamp, as the handbook says
        sim.step()
    crank = sim.start_engine(prime_s=0.05, max_crank_s=12.0)
    return sim, crank, preglow


# ---------------------------------------------------------------- starting
def test_cold_start_with_glow_plugs():
    sim, crank, preglow = cold_start(-10.0)
    assert 5.0 <= preglow <= 9.0 and 0.0 < crank < 2.0
    sim.run(20.0)
    assert 900 < sim.snapshot()["rpm"] < 1050  # cold fast idle
    assert sim.ecu.act.glow  # post-glow keeps the plugs on after a cold start
    assert not codes(sim)


def test_dead_glow_plug_misfires_until_warm_and_is_reported():
    sim, crank, _ = cold_start(-10.0, dead_plug=2)
    assert crank > 0.0
    early = []
    for _ in range(300):
        sim.step()
        early.append(sim.plant.engine.misfire[2])
    sim.run(40.0)
    assert statistics.fmean(early) > 0.05 and sim.plant.engine.misfire[2] < 0.01  # rough, then clears
    assert "P0673" in codes(sim)


def test_no_glow_plugs_no_start_in_frost():
    sim, crank, _ = cold_start(-10.0, module_failed=True)
    assert crank < 0.0 and "P0380" in codes(sim)
    sim, crank, _ = cold_start(20.0, module_failed=True)
    assert crank > 0.0  # mild weather: starts without glow


# ---------------------------------------------------------------- idle, EGR, rail
def test_warm_idle_egr_and_rail():
    sim = warm()
    sim.run(30.0)
    rows = []
    for _ in range(500):
        sim.step()
        rows.append(sim.snapshot())
    avg = lambda k: statistics.fmean(r[k] for r in rows)  # noqa: E731
    assert 770 <= avg("rpm") <= 830
    assert 20.0 < avg("egr_rate") < 45.0  # EGR at idle, fresh air on its setpoint
    assert abs(avg("maf_gps") - avg("maf_set")) < 0.1 * avg("maf_set")
    assert abs(avg("rail_bar") - avg("rail_set")) < 30.0
    assert avg("lambda_wb") > 2.0  # a diesel idles very lean
    assert not codes(sim)


# ---------------------------------------------------------------- full load
@pytest.fixture(scope="module")
def pull():
    """Full throttle in 3rd from 1,500 rpm to the governor."""
    sim = warm()
    sim.run(20.0)
    d = ScriptedDriver(sim)
    d.launch(1, 0.4, 1.5)
    d.accelerate_until(0.6, rpm=2500)
    d.shift(2, pedal_after=0.6)
    d.accelerate_until(0.6, rpm=1500, timeout=20)
    d.shift(3, pedal_after=1.0)
    bins: dict[int, list[dict]] = {}
    t0 = sim.t
    while sim.plant.engine.rpm < 4600 and sim.t - t0 < 40:
        sim.step()
        s = sim.snapshot()
        bins.setdefault(int(s["rpm"] / 250) * 250, []).append(s)
    return sim, {k: v for k, v in bins.items() if len(v) > 5}


def test_full_load_torque_and_power(pull):
    _sim, bins = pull
    tq = {k: statistics.fmean(s["torque_brake"] for s in v) for k, v in bins.items()}
    assert 250.0 <= tq[2000] <= 280.0
    kw = {k: t * k / 9549.0 for k, t in tq.items()}
    assert 78.0 <= max(kw.values()) <= 92.0


def test_boost_and_rail_follow_setpoints_without_smoke(pull):
    sim, bins = pull
    for k in (2500, 3000, 3500):
        rows = bins[k]
        boost = statistics.fmean(s["map_kpa"] for s in rows)
        boost_set = statistics.fmean(s["boost_set"] for s in rows)
        rail = statistics.fmean(s["rail_bar"] for s in rows)
        rail_set = statistics.fmean(s["rail_set"] for s in rows)
        assert abs(boost - boost_set) < 0.08 * boost_set
        assert abs(rail - rail_set) < 0.05 * rail_set
        assert min(s["lambda_wb"] for s in rows) > 1.15  # the smoke limiter holds
        assert max(s["egr_rate"] for s in rows) < 1.0  # no EGR at full load
    assert not codes(sim)


def test_turbo_lag():
    sim = warm()
    sim.run(15.0)
    d = ScriptedDriver(sim)
    d.launch(1, 0.3, 1.5)
    d.accelerate_until(0.4, rpm=2500)
    d.shift(2, pedal_after=0.3)
    d.accelerate_until(0.3, rpm=2000, timeout=20)
    d.d.pedal = 0.12  # light load at 2,000 rpm
    d.wait(1.5)
    base = sim.snapshot()["map_kpa"]
    d.d.pedal = 1.0
    t0 = sim.t
    while sim.t - t0 < 5.0:
        sim.step()
        s = sim.snapshot()
        if s["map_kpa"] >= base + 0.9 * (s["boost_set"] - base):
            break
    lag = sim.t - t0
    assert 0.5 < lag < 2.5  # the turbo needs a moment to spool


# ---------------------------------------------------------------- automatic
def test_stall_test_with_the_automatic():
    sim = warm("automatic")
    sim.run(5.0)
    sim.driver.brake = 1.0
    sim.run(0.3)
    sim.driver.selector = "D"
    sim.run(1.0)
    sim.driver.pedal = 1.0
    sim.run(4.0)
    s = sim.snapshot()
    assert 1900 < s["rpm"] < 2300 and s["kmh"] == 0.0  # converter matched to the diesel; the brakes hold
    sim.driver.pedal = 0.0
    sim.run(3.0)
    sim.driver.brake = 0.0
    sim.run(6.0)
    assert 3.0 < sim.snapshot()["kmh"] < 9.0


# ---------------------------------------------------------------- DPF
def test_service_regeneration_burns_the_soot():
    sim = warm()
    sim.plant.exhaust.soot_g = 12.0
    sim.run(20.0)
    assert sim.ecu.start_service_regen()
    t_max = 0.0
    t0 = sim.t
    while sim.t - t0 < 1500.0:
        sim.run(5.0)
        s = sim.snapshot()
        t_max = max(t_max, s["egt3_c"])
        if not s["regen"]:
            break
        assert s["rpm"] > 1900  # service regeneration: raised idle
    assert not sim.ecu.regen_active
    assert t_max > 580.0 and sim.plant.exhaust.soot_g < 4.0
    assert not codes(sim)


def test_soot_survives_a_key_cycle():
    sim = warm()
    sim.plant.exhaust.soot_g = 17.5
    kam, nvm = capture(sim, VehicleInfo(engine=D))
    again = StateStore.build_sim(kam, nvm, engine=D)
    assert again.plant.exhaust.soot_g == pytest.approx(17.5)


# ---------------------------------------------------------------- generic OBD
def obd(sim: Simulator) -> ObdServer:
    snap = diag_snapshot(sim)
    return ObdServer(lambda: snap, VehicleInfo(engine=D))


def test_diesel_pids_and_readiness():
    sim = warm()
    sim.run(20.0)
    srv = obd(sim)
    sup: set[int] = set()
    for base in (0x00, 0x20, 0x40, 0x60, 0x80, 0xA0):
        r = srv.handle(bytes([0x01, base]), False)
        if r and r[0] == 0x41:
            sup |= decode_bitmap(r[2:6], base)
    assert {0x23, 0x5D, 0x69, 0x6D, 0x70, 0x71, 0x78, 0x7A, 0x7C, 0x8B, 0xA2} <= sup
    assert not {0x03, 0x06, 0x07, 0x0E, 0x15, 0x2E, 0x32} & sup  # no trims, spark, narrow-band O2, EVAP

    def read(pid: int):
        r = srv.handle(bytes([0x01, pid]), False)
        assert r[0] == 0x41 and len(r) - 2 == MODE01[pid].length
        return MODE01[pid].decode(r[2:])

    assert read(0x51) == 4  # fuel type: diesel
    assert read(0x23) == pytest.approx(sim.readings.rail_bar * 100.0, abs=15.0)  # kPa
    cmd, act = read(0x70)
    assert act == pytest.approx(sim.readings.map_kpa, abs=0.1)
    a, b, c, d = read(0x01)
    assert b & 0x08  # compression ignition
    assert c & 0x01 and c & 0x08 and c & 0x20 and c & 0x40 and c & 0x80  # DOC, boost, EGS, PM filter, EGR
    assert not c & 0x04  # no EVAP on a diesel
    assert srv.handle(b"\x09\x0b", False)[:3] == b"\x49\x0b\x10"  # compression-ignition IUMPR
    assert srv.handle(b"\x09\x08", False)[0] == 0x7F


def test_petrol_does_not_answer_diesel_pids():
    sim = Simulator()
    sim.driver.key = "on"
    sim.run(0.5)
    srv = ObdServer(lambda: diag_snapshot(sim))
    assert srv.handle(b"\x01\x23", False)[0] == 0x7F
    assert srv.handle(b"\x01\x51", False)[2] == 0x01


def test_regeneration_shows_in_pid_8b():
    sim = warm()
    sim.plant.exhaust.soot_g = 12.0
    sim.run(10.0)
    sim.ecu.start_service_regen()
    sim.run(5.0)
    in_progress, trigger, _km = MODE01[0x8B].decode(obd(sim).handle(b"\x01\x8b", False)[2:])
    assert in_progress and trigger > 0.0
