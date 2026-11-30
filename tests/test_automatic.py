# SPDX-License-Identifier: GPL-3.0-or-later
"""6-speed automatic with torque converter and TCM (DESIGN §15)."""

import time
import uuid

import can
import pytest

from ecusim.driving import ScriptedDriver, automatic_drive_cycle
from ecusim.elm.emulator import CarLink, Elm327
from ecusim.faults.manager import FaultSetting
from ecusim.obd.can_transport import CanConfig, EcuCanServer
from ecusim.obd.datasource import diag_snapshot, tcm_snapshot
from ecusim.obd.pids import MODE01
from ecusim.obd.server import ObdServer, tcm_server
from ecusim.obd.vehicle_info import TcmInfo
from ecusim.persistence import StateStore, capture
from ecusim.plant.automatic import AUTO_RATIOS, converter_torques
from ecusim.runtime import RealtimeRunner
from ecusim.sim import Simulator


def warm_auto(seed: int = 3, fault: FaultSetting | None = None) -> Simulator:
    sim = Simulator(ambient_c=20.0, seed=seed, gearbox="automatic")
    sim.plant.set_warm()
    sim.sensors = type(sim.sensors)(sim.rng)
    if fault is not None:
        sim.faults.set(fault)
    assert sim.start_engine() > 0
    return sim


def into_d(sim: Simulator, brake: float = 0.5) -> None:
    sim.driver.brake = brake
    sim.run(0.3)
    sim.driver.selector = "D"
    sim.run(1.0)


# ---------------------------------------------------------------- torque converter
def test_converter_law():
    t_p, t_t = converter_torques(2400.0, 0.0)
    assert t_p == pytest.approx(144.0) and t_t == pytest.approx(2.0 * t_p)  # stall: torque doubled
    t_p, t_t = converter_torques(2000.0, 2000.0 * 0.9)
    assert t_t == pytest.approx(t_p)  # above the coupling point: a fluid coupling
    assert converter_torques(2000.0, 2000.0) == (0.0, 0.0)
    t_p, t_t = converter_torques(1500.0, 2000.0)  # coasting: the wheels drive the engine
    assert t_p < 0.0 and t_t < 0.0


def test_stall_test_and_creep():
    sim = warm_auto()
    into_d(sim, brake=1.0)
    sim.driver.pedal = 1.0
    sim.run(3.0)
    s = sim.snapshot()
    assert 2250 < s["rpm"] < 2550 and s["kmh"] == 0.0  # stall speed, the brakes hold the car
    sim.driver.pedal = 0.0
    sim.run(2.0)
    assert 600 < sim.snapshot()["rpm"] < 900  # idle holds against the converter's load in D
    sim.driver.brake = 0.0
    sim.run(6.0)
    assert 3.0 < sim.snapshot()["kmh"] < 9.0  # creep


def test_shifts_lockup_and_kickdown():
    sim = warm_auto()
    into_d(sim)
    sim.driver.brake = 0.0
    sim.driver.pedal = 0.5
    seen, max_dv, v_prev = set(), 0.0, sim.plant.vehicle.v
    for _ in range(3500):
        sim.step()
        seen.add(sim.tcm.gear)
        max_dv = max(max_dv, abs(sim.plant.vehicle.v - v_prev))
        v_prev = sim.plant.vehicle.v
    assert {1, 2, 3, 4} <= seen
    assert max_dv < 0.1  # the road speed never jumps at a shift (10 ms steps)
    sim.driver.pedal = 0.3
    sim.run(15.0)
    s = sim.snapshot()
    assert s["tcc_locked"] == 1.0 and abs(s["tcc_slip"]) < 5.0  # lock-up at a steady cruise
    gear = sim.tcm.gear
    sim.driver.pedal = 1.0
    sim.run(0.5)
    assert sim.tcm.gear < gear  # kickdown
    sim.driver.pedal = 0.0
    sim.driver.brake = 0.4
    sim.run(30.0)
    assert sim.snapshot()["kmh"] == 0.0 and sim.tcm.gear == 1 and sim.ecu.mode == "run"


def test_reverse_park_and_manual_mode():
    sim = warm_auto()
    sim.driver.brake = 0.5
    sim.driver.selector = "R"
    sim.run(1.0)
    sim.driver.brake = 0.0
    sim.driver.pedal = 0.2
    sim.run(4.0)
    assert sim.tcm.gear == -1 and sim.plant.vehicle.v < -1.0
    sim.driver.pedal = 0.0
    sim.driver.brake = 0.6
    sim.run(3.0)
    sim.driver.selector = "P"
    sim.driver.brake = 0.0
    sim.plant.vehicle.grade_pct = 15.0
    sim.run(3.0)
    assert sim.plant.vehicle.v == 0.0  # the parking pawl holds on a hill
    sim.plant.vehicle.grade_pct = 0.0
    sim.driver.brake = 0.5
    sim.driver.selector = "M"
    sim.driver.gear = 1
    sim.run(0.5)
    sim.driver.brake = 0.0
    sim.driver.pedal = 0.6
    sim.run(5.0)
    assert sim.tcm.gear == 1  # M holds the chosen gear
    sim.driver.gear = 3
    sim.run(3.0)
    assert sim.tcm.gear == 3


def test_starter_only_in_p_or_n():
    sim = Simulator(ambient_c=20.0, gearbox="automatic")
    sim.driver.selector = "D"
    sim.driver.key = "start"
    sim.run(1.0)
    assert sim.plant.engine.rpm < 10.0
    sim.driver.selector = "N"
    sim.run(2.0)
    assert sim.plant.engine.rpm > 100.0


def test_healthy_cycle_sets_no_codes():
    sim = warm_auto()
    automatic_drive_cycle(sim, cruise_s=60.0)
    assert sim.ecu.mode == "run"
    assert sim.tcm.dtc.pending == [] and sim.ecu.diag.dtc.pending == []


@pytest.mark.parametrize("key,mode,cyl,code", [
    ("gear_slip", "", 3, "P0733"),
    ("tcc_stuck_off", "", 1, "P0741"),
    ("tcc_stuck_on", "", 1, "P0742"),
    ("shift_solenoid", "", 1, "P0750"),
    ("s_tss", "open", 1, "P0715"),
    ("s_oss", "open", 1, "P0720"),
    ("s_tft", "open", 1, "P0713"),
    ("s_range", "open", 1, "P0705"),
])
def test_transmission_faults_set_their_codes(key, mode, cyl, code):
    sim = warm_auto(fault=FaultSetting(key, mode=mode, cylinder=cyl))
    automatic_drive_cycle(sim, cruise_s=60.0)
    assert code in sim.tcm.dtc.pending
    assert not [c for c in sim.ecu.diag.dtc.pending if c != "P0700"]  # the ECM does not blame its own sensors


def test_tcm_codes_light_the_mil_through_the_ecm():
    """Two trips with a TCM fault: confirmed in the TCM, which requests the MIL; the ECM stores P0700."""
    sim = warm_auto(fault=FaultSetting("shift_solenoid", cylinder=2))
    for trip in range(2):
        into_d(sim)
        sim.driver.brake = 0.0
        sim.driver.pedal = 0.4
        sim.run(40.0)
        if trip == 0:
            assert "P0755" in sim.tcm.dtc.pending and not sim.tcm.mil
            sim.driver.pedal, sim.driver.brake = 0.0, 0.6
            sim.run(15.0)
            sim.driver.selector = "P"
            sim.driver.key = "off"
            sim.run(1.0)
            assert sim.start_engine() > 0
    assert "P0755" in sim.tcm.dtc.confirmed and sim.tcm.mil
    assert "P0700" in sim.ecu.diag.dtc.confirmed and sim.ecu.diag.dtc.mil_on


def test_tcm_memory_survives_a_restart(tmp_path):
    sim = warm_auto(fault=FaultSetting("s_oss", mode="open"))
    automatic_drive_cycle(sim, cruise_s=30.0)
    assert "P0720" in sim.tcm.dtc.pending
    store = StateStore(tmp_path)
    store.save(*capture(sim, TcmInfo()))
    kam, nvm = store.load()
    again = StateStore.build_sim(kam, nvm, gearbox="automatic")
    assert "P0720" in again.tcm.dtc.pending


# ---------------------------------------------------------------- diagnostics on the bus
def test_torque_and_gear_pids():
    sim = warm_auto()
    into_d(sim)
    ecm = ObdServer(lambda: diag_snapshot(sim))
    aux = MODE01[0x65].decode(ecm.handle(b"\x01\x65", False)[2:])
    assert aux == (0x02, 0x02)  # automatic, in drive
    assert MODE01[0x63].decode(ecm.handle(b"\x01\x63", False)[2:]) == 158
    actual = MODE01[0x62].decode(ecm.handle(b"\x01\x62", False)[2:])
    friction = MODE01[0x8E].decode(ecm.handle(b"\x01\x8e", False)[2:])
    assert 0 < friction < actual < 60
    assert ecm.handle(b"\x01\xa4", True) is None  # the gear is not the ECM's
    sim.driver.brake = 0.0
    sim.driver.pedal = 0.4
    sim.run(12.0)
    tcm = tcm_server(lambda: tcm_snapshot(sim), TcmInfo())
    gear, ratio = MODE01[0xA4].decode(tcm.handle(b"\x01\xa4", False)[2:])
    assert gear == sim.tcm.gear and ratio == pytest.approx(AUTO_RATIOS[gear], rel=0.08)
    assert tcm.handle(b"\x09\x0a", False)[3:7] == b"TCM\x00"
    manual = Simulator(ambient_c=20.0)
    assert tcm_server(lambda: tcm_snapshot(manual), TcmInfo()).handle(b"\x01\x00", True) is None  # not fitted


def _frames(bus: can.BusABC, wait: float = 0.4) -> list[can.Message]:
    out, end = [], time.monotonic() + wait
    while time.monotonic() < end:
        m = bus.recv(timeout=0.05)
        if m is not None:
            out.append(m)
    return out


@pytest.mark.parametrize("extended", [False, True], ids=["11bit", "29bit"])
def test_two_modules_on_can(extended):
    channel = f"ecusim-auto-{uuid.uuid4().hex}"
    cfg = CanConfig(interface="virtual", channel=channel, extended=extended)
    sim = warm_auto()
    into_d(sim)
    runner = RealtimeRunner(sim)
    srv = EcuCanServer(cfg, ObdServer(runner.diag_source).handle, runner.powered,
                       modules=[("TCM", tcm_server(lambda: runner.latest_tcm, TcmInfo()).handle)])
    runner.start()
    srv.start()
    tester = can.Bus(interface="virtual", channel=channel)
    try:
        func, ecm_rsp, tcm_req, tcm_rsp = ((0x18DB33F1, 0x18DAF110, 0x18DA18F1, 0x18DAF118) if extended
                                           else (0x7DF, 0x7E8, 0x7E1, 0x7E9))
        tester.send(can.Message(arbitration_id=func, is_extended_id=extended, data=b"\x02\x01\x00" + bytes(5)))
        got = {m.arbitration_id: bytes(m.data) for m in _frames(tester)}
        assert got[ecm_rsp][1:3] == b"\x41\x00" and got[tcm_rsp][1:3] == b"\x41\x00"  # both answer
        tester.send(can.Message(arbitration_id=tcm_req, is_extended_id=extended, data=b"\x02\x01\xa4" + bytes(5)))
        got = [m for m in _frames(tester) if m.arbitration_id != tcm_req]
        assert [m.arbitration_id for m in got] == [tcm_rsp] and bytes(got[0].data)[1:3] == b"\x41\xa4"
    finally:
        tester.shutdown()
        srv.stop()
        runner.stop()


def test_elm327_shows_both_modules():
    sim = warm_auto()
    into_d(sim)
    ecm = ObdServer(lambda: diag_snapshot(sim))
    tcm = tcm_server(lambda: tcm_snapshot(sim), TcmInfo())
    e = Elm327(CarLink(ecm.handle, lambda: True, lambda: 14.0, lambda: (False, 500_000, 0xAA),
                       modules=[("TCM", tcm.handle)]), latency_s=0.0)

    def talk(cmd):
        (r,) = e.feed((cmd + "\r").encode())
        return [x for x in r.body[:-1].split("\r") if x]

    for c in ("ATE0", "ATSP6", "ATH1"):
        talk(c)
    lines = talk("0100")
    assert [x[:3] for x in lines] == ["7E8", "7E9"]
    talk("ATSH7E1")
    assert talk("01A4")[0].startswith("7E9 06 41 A4")
    assert talk("010C") == ["7E9 03 7F 01 12"]  # engine speed is the ECM's


def test_scripted_driver_works_with_the_automatic():
    sim = warm_auto()
    into_d(sim)
    sim.driver.brake = 0.0
    d = ScriptedDriver(sim)
    d.accelerate_until(0.5, kmh=50.0, timeout=40.0)
    d.hold_speed(50.0, 20.0)
    assert 45.0 < sim.snapshot()["kmh"] < 55.0
