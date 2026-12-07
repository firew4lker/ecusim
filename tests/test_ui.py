# SPDX-License-Identifier: GPL-3.0-or-later
"""UI smoke tests (offscreen). Skipped when PySide6 is not installed."""

import os
import time

import pytest

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
pytest.importorskip("PySide6")
pytest.importorskip("pyqtgraph")

from PySide6.QtCore import Qt  # noqa: E402
from PySide6.QtTest import QTest  # noqa: E402
from PySide6.QtWidgets import QApplication  # noqa: E402

from ecusim.ui.controller import SimController  # noqa: E402
from ecusim.ui.gauges import Cluster, coolant_fraction  # noqa: E402
from ecusim.ui.main_window import MainWindow  # noqa: E402


@pytest.fixture(scope="module")
def app():
    return QApplication.instance() or QApplication([])


@pytest.fixture
def win(app):
    ctl = SimController(ambient_c=15.0)
    w = MainWindow(ctl)
    w.isActiveWindow = lambda: True  # offscreen windows are never "active"
    w.show()
    yield w
    w.close()


def pump(app, seconds):
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        app.processEvents()
        time.sleep(0.005)


def wait_for(app, pred, timeout):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if pred():
            return True
        pump(app, 0.02)
    return False


def test_keyboard_start_and_drive_away(app, win):
    ctl = win.ctl
    QTest.keyPress(win, Qt.Key.Key_K)
    assert wait_for(app, lambda: ctl.latest["mode"] == 3, 5.0)
    QTest.keyRelease(win, Qt.Key.Key_K)
    pump(app, 2.0)
    assert ctl.latest["key"] == 2.0

    QTest.keyClick(win, Qt.Key.Key_1)
    assert wait_for(app, lambda: ctl.latest["shift_refused"] == 1.0, 1.0)  # clutch not pressed
    assert ctl.latest["gear"] == 0.0

    QTest.keyPress(win, Qt.Key.Key_Space)
    assert wait_for(app, lambda: ctl.latest["clutch"] > 90.0, 1.0)
    QTest.keyClick(win, Qt.Key.Key_1)
    assert wait_for(app, lambda: ctl.latest["gear"] == 1.0, 1.0)
    win.driver.gas.hold = True
    win.driver.gas.set_value(0.25)
    QTest.keyRelease(win, Qt.Key.Key_Space)  # slow keyboard release ramp
    assert wait_for(app, lambda: ctl.latest["kmh"] > 8.0, 6.0)
    assert ctl.latest["mode"] == 3  # did not stall


def test_tabs_refresh_without_errors(app, win):
    for tab in (win.live, win.charts, win.can, win.env, win.vinfo):
        win.tabs.setCurrentWidget(tab)
        pump(app, 0.3)
    assert win.live.obd.rowCount() > 40


def test_bulb_check_lamps(app):
    c = Cluster()
    s = {"key": 2.0, "rpm": 0.0, "kmh": 0.0, "ect_c": 15.0, "fuel_pct": 60.0, "gear": 0.0, "odometer_km": 0.0,
         "trip_km": 0.0, "ambient_c": 15.0, "shift_refused": 0.0, "starter": 0.0, "alt_a": 0.0, "handbrake": 1.0,
         "fan": 0.0, "lights": 0.0}
    c.update_from(s, 0, 1)
    lit = {k for k, lamp in c.lamps.items() if lamp.state}
    assert {"CHECK", "EPC", "BATT", "OIL", "BRAKE"} <= lit


def test_coolant_needle_parks_mid_scale():
    assert coolant_fraction(15.0) == 0.0
    assert coolant_fraction(85.0) == pytest.approx(0.5)
    assert coolant_fraction(100.0) == pytest.approx(0.5)
    assert coolant_fraction(125.0) == pytest.approx(1.0)


def test_controller_resets_keep_odometer_and_trims(app):
    ctl = SimController(ambient_c=20.0)
    try:
        ctl.runner.submit(lambda s: (setattr(s.plant.vehicle, "odometer_m", 12345.0),
                                     s.ecu.fuel.ltft.__setitem__(0, 0.04)))
        pump(app, 0.1)
        ctl.warm_restart()
        pump(app, 0.2)
        sim = ctl.current_sim
        assert sim.plant.vehicle.odometer_m == pytest.approx(12345.0, abs=1.0)
        assert sim.ecu.fuel.ltft[0] == pytest.approx(0.04)
        assert sim.plant.thermal.coolant_c > 80.0
        ctl.reset_cold(-5.0)
        pump(app, 0.2)
        assert ctl.current_sim.plant.thermal.coolant_c == pytest.approx(-5.0)
    finally:
        ctl.shutdown()


def test_trip_and_odometer_reset(app, win):
    ctl = win.ctl
    ctl.runner.submit(lambda s: (setattr(s.plant.vehicle, "odometer_m", 12345.0),
                                 setattr(s.plant.vehicle, "trip_m", 678.0)))
    pump(app, 0.1)
    ctl.warm_restart()  # the trip survives a key cycle, like the odometer
    pump(app, 0.2)
    assert ctl.current_sim.plant.vehicle.trip_m == pytest.approx(678.0, abs=1.0)
    info = win.cluster.info
    QTest.mouseClick(info, Qt.MouseButton.LeftButton, pos=info.rect().center())
    assert wait_for(app, lambda: ctl.current_sim.plant.vehicle.trip_m == 0.0, 1.0)
    assert ctl.current_sim.plant.vehicle.odometer_m == pytest.approx(12345.0, abs=1.0)
    ctl.reset_odometer()
    assert wait_for(app, lambda: ctl.current_sim.plant.vehicle.odometer_m == 0.0, 1.0)


def test_elm_tab_switches_tcp(app, win):
    import socket

    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        port = s.getsockname()[1]
    panel = win.elm
    win.tabs.setCurrentWidget(panel)
    panel.tcp_port.setValue(port)
    panel.switch["tcp"].setChecked(True)
    assert win.ctl.elm.is_running("tcp") and not panel.tcp_port.isEnabled()
    c = socket.create_connection(("127.0.0.1", port), timeout=5)
    c.sendall(b"ATI\r")
    buf = b""
    while not buf.endswith(b">"):
        buf += c.recv(256)
    assert b"ELM327" in buf
    pump(app, 0.3)
    assert "connected" in panel.state["tcp"].text()
    c.close()
    panel.switch["tcp"].setChecked(False)
    assert not win.ctl.elm.is_running("tcp") and panel.tcp_port.isEnabled()
    panel.switch["serial"].setChecked(True)  # no port chosen: refused, switch goes back off
    assert not panel.switch["serial"].isChecked() and "no serial port" in panel.state["serial"].text()


def test_engine_sound_switch(app, tmp_path):
    import json

    from ecusim.sound.player import unavailable

    ctl = SimController(ambient_c=20.0, state_dir=tmp_path)
    w = MainWindow(ctl)
    w.isActiveWindow = lambda: True
    w.show()
    try:
        d = w.driver
        d.volume.setValue(0)  # stay silent during the test
        QTest.keyClick(w, Qt.Key.Key_M)
        pump(app, 0.3)
        if unavailable():
            assert not d.sound.isChecked() and "No sound" in d.sound.toolTip()
        else:
            assert d.sound.isChecked() and w.sound.playing
            saved = json.loads((tmp_path / "config.json").read_text())["sound"]
            assert saved == {"enabled": True, "volume": 0, "type": "stock"}
            d.sound_type.setCurrentIndex(d.sound_type.findData("sport"))
            assert w.sound.profile == "sport" and w.sound._synth.profile == "sport"
            assert json.loads((tmp_path / "config.json").read_text())["sound"]["type"] == "sport"
            QTest.keyClick(w, Qt.Key.Key_M)
            assert not w.sound.playing
    finally:
        w.close()


def test_can_trace_refresh_is_fast_when_full(app, win):
    """A full trace (fast ELM327 polling) once took ~3 s per refresh and froze the window."""
    from ecusim.obd.can_transport import TraceEntry

    now = time.monotonic()
    for i in range(2000):
        win.ctl.elm.trace.append(TraceEntry(now + i * 0.001, "tx" if i % 2 else "rx", 0x7E8 if i % 2 else 0x7DF,
                                            False, bytes([0x04, 0x41, 0x0C, i % 256, 0x20, 0xAA, 0xAA, 0xAA])))
    win.tabs.setCurrentWidget(win.can)
    t0 = time.perf_counter()
    win.can.refresh()
    first = time.perf_counter() - t0
    win.ctl.elm.trace.append(TraceEntry(now + 3.0, "rx", 0x7DF, False, bytes(8)))
    t0 = time.perf_counter()
    win.can.refresh()
    second = time.perf_counter() - t0
    assert win.can.trace.rowCount() == 200
    assert first < 0.2 and second < 0.2, (first, second)
    t0 = time.perf_counter()
    win.can.refresh()  # nothing new: no work
    assert time.perf_counter() - t0 < 0.01


def test_charts_draw_fast_with_a_full_history(app, win):
    """Wide antialiased pens made every chart redraw stall the window (~60 ms, ~120 ms on high-DPI)."""
    from ecusim.sim import Simulator

    charts = win.charts
    for cb in charts.combos:
        cb.setCurrentText("Fuel trims")
    for curves in charts.curves:
        for _, curve in curves:
            assert curve.opts["pen"].widthF() <= 1.0
    sim = Simulator(ambient_c=20.0)
    sim.start_engine()
    win._ui_timer.stop()
    charts.buf.clear()
    for i in range(charts.buf.maxlen):
        sim.step()
        charts.record(sim.snapshot())
    win.tabs.setCurrentWidget(charts)
    pump(app, 0.2)
    times = []
    for _ in range(5):
        sim.step()
        charts.record(sim.snapshot())
        t0 = time.perf_counter()
        charts.refresh()
        charts.glw.viewport().repaint()
        times.append(time.perf_counter() - t0)
    assert sorted(times)[2] < 0.1, times


def test_shifter_has_six_gears(app, win):
    sh = win.driver.shifter
    assert set(sh.LAYOUT) == {-1, 0, 1, 2, 3, 4, 5, 6}
    asked = []
    sh.gear_requested.connect(asked.append)
    QTest.mouseClick(sh, Qt.MouseButton.LeftButton, pos=sh._pos(6).toPoint())
    assert asked == [6]


def test_automatic_gearbox_in_the_ui(app, win):
    ctl = win.ctl
    vinfo = win.vinfo
    vinfo.gearbox.setCurrentIndex(vinfo.gearbox.findData("automatic"))
    ctl.set_key("on")
    pump(app, 0.3)
    vinfo._fit_gearbox()
    assert ctl.gearbox == "manual" and "OFF" in vinfo.gearbox_state.text()  # only with the ignition off
    ctl.set_key("off")
    pump(app, 0.3)
    vinfo._fit_gearbox()
    assert wait_for(app, lambda: ctl.gearbox == "automatic", 2.0)
    pump(app, 0.3)
    d = win.driver
    assert d.sel_box.isVisibleTo(win) and not d.gear_box.isVisibleTo(win) and not d.clutch.isVisibleTo(win)
    ctl.set_key("on")
    pump(app, 0.3)
    QTest.keyClick(win, Qt.Key.Key_D)  # brake not pressed: the interlock keeps it in P
    pump(app, 0.4)
    assert ctl.current_sim.driver.selector == "P" and ctl.latest.get("selector_refused") == 1.0
    assert win.cluster.info.message == "PRESS BRAKE TO SHIFT"
    ctl.set_driver(brake=0.5)
    pump(app, 0.2)
    QTest.keyClick(win, Qt.Key.Key_D)
    assert wait_for(app, lambda: ctl.current_sim.driver.selector == "D", 1.0)
    pump(app, 0.3)
    assert win.cluster.info.gear.startswith("D") and d.selector.buttons["D"].isChecked()
    QTest.keyClick(win, Qt.Key.Key_Plus)  # tap +: manual mode
    assert wait_for(app, lambda: ctl.current_sim.driver.selector == "M", 1.0)
    win.diag.module.setCurrentIndex(1)
    win.tabs.setCurrentWidget(win.diag)
    win.diag.refresh()
    assert "MIL" in win.diag.mil.text()


def test_fit_the_2_0_engine_in_the_ui(app, win):
    ctl, vinfo = win.ctl, win.vinfo
    assert "1.6" in win.windowTitle()
    vinfo.engine.setCurrentIndex(vinfo.engine.findData("2.0"))
    ctl.set_key("on")
    pump(app, 0.3)
    vinfo._fit_engine()
    assert ctl.engine == "1.6" and "OFF" in vinfo.engine_state.text()  # only with the ignition off
    ctl.set_key("off")
    pump(app, 0.3)
    vinfo._fit_engine()
    assert wait_for(app, lambda: ctl.engine == "2.0", 2.0)
    pump(app, 0.3)
    assert "2.0" in win.windowTitle() and win.cluster.tach.red_from == 6300.0
    assert vinfo.calid.text() == "SIM20DOHC-E0101" and vinfo.vin.text()[5:7] == "20"
    assert ctl.obd_tcm.info.vin == ctl.info.vin  # one VIN for both modules
    assert ctl.current_sim.ecu.cal.DISPLACEMENT_M3 == 1.999e-3


def test_diagnostics_tab_is_fast_while_mode06_changes(app, win):
    """At idle the misfire counters change all the time; the Mode 06 table once took ~120 ms per refresh."""
    diag = win.diag
    win.tabs.setCurrentWidget(diag)
    pump(app, 0.3)
    m06 = dict(win.ctl.latest_diag["mode06"])
    assert len(m06) > 10
    times = []
    for i in range(12):
        mid = 0xA1 + i % 4  # misfire counts of cylinder 1-4: change the value bytes
        raw = bytearray(m06[mid])
        raw[3:5] = (100 + i).to_bytes(2, "big")
        m06[mid] = bytes(raw)
        t0 = time.perf_counter()
        diag._show_mode06(m06)
        times.append(time.perf_counter() - t0)
    assert sorted(times)[6] < 0.03, times
    assert diag.m06.item(0, 3) is not None


def test_hand_throttle_holds_gas(app, win):
    ctl = win.ctl
    sim_pedal = lambda: ctl.call(lambda s: s.driver.pedal)  # noqa: E731
    win.driver.hand.setValue(30)
    assert wait_for(app, lambda: abs(sim_pedal() - 0.30) < 1e-3, 1.0)
    assert win.driver.gas.value == pytest.approx(0.30)
    QTest.keyPress(win, Qt.Key.Key_W)  # pedal adds on top of the hand throttle
    assert wait_for(app, lambda: sim_pedal() > 0.5, 1.5)
    QTest.keyRelease(win, Qt.Key.Key_W)
    assert wait_for(app, lambda: abs(sim_pedal() - 0.30) < 1e-3, 2.0)  # back to the held level, not zero
    QTest.keyClick(win, Qt.Key.Key_BracketRight)
    assert win.driver.hand.value() == 35
    QTest.keyClick(win, Qt.Key.Key_G)
    assert win.driver.hand.value() == 0
    assert wait_for(app, lambda: sim_pedal() == 0.0, 1.0)  # exactly zero, not a float residue


def test_windows_terminate_process_keeps_the_64_bit_handle():
    """ctypes defaults to 32-bit ints: the pseudo handle -1 of GetCurrentProcess got truncated, TerminateProcess
    failed silently and the crashing DLL teardown ran (access violation at exit on Windows). Real ctypes calls
    through C stand-ins for the two kernel32 functions."""
    import ctypes
    import types

    from ecusim.ui.app import _terminate_windows_process

    pseudo = 0xFFFFFFFFFFFFFFFF  # (HANDLE)-1, "this process"
    got = {}

    get_cb = ctypes.CFUNCTYPE(ctypes.c_void_p)(lambda: pseudo)

    def record(handle, code):
        got.update(handle=handle, code=code)
        return 1

    term_cb = ctypes.CFUNCTYPE(ctypes.c_int, ctypes.c_void_p, ctypes.c_uint)(record)

    def foreign(cb):  # a plain function pointer with ctypes' default (32-bit int) types, like windll's
        return ctypes.CFUNCTYPE(ctypes.c_int)(ctypes.cast(cb, ctypes.c_void_p).value)

    old_style = foreign(get_cb)()
    assert old_style != pseudo  # what the first version passed on: truncated

    k = types.SimpleNamespace(GetCurrentProcess=foreign(get_cb), TerminateProcess=foreign(term_cb))
    _terminate_windows_process(3, kernel32=k)
    assert got == {"handle": pseudo, "code": 3}


def test_battery_disconnect_keeps_the_car(app):
    """The ECM is recreated on a battery disconnect; it must keep the gearbox and the engine's calibration."""
    ctl = SimController(ambient_c=20.0, gearbox="automatic", engine="2.0")
    try:
        ctl.battery_disconnect()
        pump(app, 0.3)
        ecu = ctl.current_sim.ecu
        assert ecu.gearbox == "automatic" and ecu.cal.DISPLACEMENT_M3 == 1.999e-3
    finally:
        ctl.shutdown()


def test_diesel_in_the_ui(app, win):
    ctl, vinfo = win.ctl, win.vinfo
    vinfo.engine.setCurrentIndex(vinfo.engine.findData("1.6d"))
    vinfo._fit_engine()
    assert wait_for(app, lambda: ctl.engine == "1.6d", 2.0)
    pump(app, 0.3)
    assert "diesel" in win.windowTitle() and win.cluster.tach.red_from == 4500.0
    assert win.cluster.lamps["GLOW"].isVisibleTo(win) and win.cluster.lamps["DPF"].isVisibleTo(win)
    win.tabs.setCurrentWidget(win.monitors)
    pump(app, 0.4)
    names = {win.monitors.table.item(r, 0).text() for r in range(win.monitors.table.rowCount())
             if win.monitors.table.item(r, 0)}
    assert "PM filter" in names and "EVAP system" not in names  # the diesel's own monitor set
    ctl.set_key("on")
    pump(app, 0.4)
    assert ctl.latest.get("glow_lamp") == 1.0 and win.cluster.info.message.startswith("PREHEATING")
    win.tabs.setCurrentWidget(win.live)
    pump(app, 0.4)
    live = win.live
    shown = {live.pids[r] for r in range(len(live.pids)) if not live.obd.isRowHidden(r)}
    assert 0x23 in shown and 0x06 not in shown  # rail pressure yes, fuel trims no
    win.tabs.setCurrentWidget(win.faults)
    pump(app, 0.4)
    assert win.faults._items["coil"].isHidden() and not win.faults._items["glow_plug"].isHidden()
    win.tabs.setCurrentWidget(win.diag)
    pump(app, 0.4)
    assert win.diag.regen.isVisibleTo(win)
    ctl.set_key("off")
    pump(app, 0.3)


def test_hybrid_in_the_ui(app, win):
    ctl, vinfo = win.ctl, win.vinfo
    vinfo.engine.setCurrentIndex(vinfo.engine.findData("2.0p"))
    vinfo._fit_engine()
    assert wait_for(app, lambda: ctl.engine == "2.0p", 2.0)
    pump(app, 0.4)
    assert "plug-in hybrid" in win.windowTitle() and ctl.gearbox == "ecvt"
    assert win.cluster.lamps["READY"].isVisibleTo(win) and win.driver.selector.buttons["B"].isVisibleTo(win)
    assert not win.driver.clutch.isVisibleTo(win) and win.driver.ev.isVisibleTo(win)
    ctl.set_driver(brake=0.5)
    ctl.set_key("on")
    pump(app, 0.3)
    ctl.set_key("start")
    assert wait_for(app, lambda: ctl.latest.get("ready") == 1.0, 2.0)
    ctl.set_key("on")
    pump(app, 0.4)
    assert win.cluster.lamps["CHECK"].state == 0  # READY ends the bulb check although the engine is stopped
    cl = win.cluster
    assert cl.power.isVisibleTo(win) and not cl.tach.isVisibleTo(win) and cl.battery.isVisibleTo(win)
    assert cl.battery.soc > 50.0 and cl.power.ready
    ctl.set_selector("D")
    ctl.set_driver(brake=0.0, pedal=0.5)
    assert wait_for(app, lambda: cl.battery.flow() == "discharge" and cl.power.pct > 0.0, 5.0)
    assert wait_for(app, lambda: ctl.latest.get("kmh", 0.0) > 40.0, 10.0)
    ctl.set_driver(pedal=0.0, brake=0.3)
    assert wait_for(app, lambda: cl.battery.flow() == "charge" and cl.power.pct < 0.0, 3.0)  # regeneration
    ctl.set_driver(brake=0.6)
    ctl.set_selector("P")
    win.tabs.setCurrentWidget(win.diag)
    pump(app, 0.4)
    assert win.diag.inspection.isVisibleTo(win) and win.diag.module.model().item(3).isEnabled()  # BMS
    win.tabs.setCurrentWidget(win.env)
    pump(app, 0.4)
    assert win.env.plug_widget.isVisibleTo(win)
    win.tabs.setCurrentWidget(win.faults)
    pump(app, 0.4)
    assert not win.faults._items["hv_isolation"].isHidden() and win.faults._items["alternator"].isHidden()
    assert not win.faults._items["coil"].isHidden()  # the hybrid's engine is the petrol engine
    ctl.set_key("off")
    pump(app, 0.3)



def test_changing_between_the_hybrids_and_back(app, win):
    """Plug-in ↔ hybrid ↔ conventional: the simulation keeps running, the Environment tab follows, and a
    conventional engine gets the gearbox chosen before the hybrid."""
    ctl, vinfo, env = win.ctl, win.vinfo, win.env
    vinfo.gearbox.setCurrentIndex(vinfo.gearbox.findData("automatic"))
    vinfo._fit_gearbox()
    assert wait_for(app, lambda: ctl.gearbox == "automatic", 2.0)
    for engine, plug_row, gearbox in (("2.0p", True, "ecvt"), ("2.0h", False, "ecvt"), ("2.0p", True, "ecvt"),
                                      ("1.6", False, "automatic")):
        win.tabs.setCurrentWidget(vinfo)
        vinfo.engine.setCurrentIndex(vinfo.engine.findData(engine))
        vinfo._fit_engine()
        assert wait_for(app, lambda: ctl.engine == engine and ctl.latest.get("plug_in", 0.0) == float(plug_row), 2.0)
        win.tabs.setCurrentWidget(env)
        pump(app, 0.4)
        assert ctl.gearbox == gearbox and env.plug_widget.isVisibleTo(win) == plug_row
        if plug_row:
            env.plug.setChecked(True)
            assert wait_for(app, lambda: ctl.latest.get("plugged") == 1.0, 2.0)
        else:
            assert not env.plug.isChecked()  # the plug-in's cable stays with the plug-in
        if engine == "2.0h":
            ctl.reset_cold()
            pump(app, 0.3)
            assert ctl.engine == "2.0h"
    t0 = ctl.latest["t"]
    assert wait_for(app, lambda: ctl.latest["t"] > t0, 2.0)  # still running
