# SPDX-License-Identifier: GPL-3.0-or-later
"""Transmission control module for the 6-speed automatic (DESIGN §15.4, §15.7, §15.8).

A second control module with its own sensors (``TcmReadings``), its own trouble codes and its own OBD view.
It talks to the ECM over the (simulated) powertrain bus: pedal, engine speed and brake in; torque reduction
during shifts and the drive-engaged state out.
"""

from __future__ import annotations

import math

from ..core.signals import KEY_START, DriverInputs, TcmReadings
from ..core.tables import clamp
from ..ecu.diag.codes import DESCRIPTIONS
from ..ecu.diag.dtc import DtcManager
from ..plant.automatic import AUTO_FINAL_DRIVE, AUTO_RATIOS, TcmCommand

WHEEL_RADIUS_M = 0.305
SOLENOID_CODES = ("P0750", "P0755", "P0760", "P0765")
LIMP_GEAR = 3
MIN_SHIFT_GAP_S = 0.7
TCM_CODES = {c: d for c, d in DESCRIPTIONS.items() if c.startswith("P07") or c == "P0218"}


def shift_points(pedal_pct: float) -> tuple[float, float]:
    """(upshift, downshift) engine-side speed in rpm for a pedal position. Early, quiet shifts at light pedal,
    up to ~6000 rpm at full; downshifts well below the speed an upshift lands on (every step is 26-43 %), so
    the box never hunts."""
    p = clamp(pedal_pct, 0.0, 100.0)
    up = 1500.0 + 30.0 * p + 37.5 * max(0.0, p - 60.0)
    down = 900.0 + 12.0 * p
    return up, down


def oss_to_kmh(oss_rpm: float) -> float:
    return oss_rpm / AUTO_FINAL_DRIVE * 2.0 * math.pi * WHEEL_RADIUS_M * 60.0 / 1000.0


class _Debounce:
    """Fails after ``fail_s`` of a bad condition, passes after ``pass_s`` of a good one (while testable)."""

    def __init__(self, code: str, fail_s: float, pass_s: float = 10.0):
        self.code, self.fail_s, self.pass_s = code, fail_s, pass_s
        self.t_bad = self.t_good = 0.0
        self.active = False

    def update(self, dt: float, bad: bool, report, testable: bool = True) -> bool:
        if not testable:
            self.t_bad = self.t_good = 0.0
            return self.active
        if bad:
            self.t_good = 0.0
            self.t_bad += dt
            if self.t_bad >= self.fail_s:
                if not self.active or self.t_bad >= self.fail_s + 5.0:
                    report(self.code, True)
                    self.t_bad = self.fail_s
                self.active = True
        else:
            self.t_bad = 0.0
            self.t_good += dt
            if self.t_good >= self.pass_s:
                report(self.code, False)
                self.t_good = 0.0
                self.active = False
        return self.active


class TCM:
    def __init__(self, upshift_rpm: float = 6500.0, shift_scale: float = 1.0) -> None:
        self.upshift_rpm = upshift_rpm  # M mode: shifts up itself here, below the engine's rev limiter
        self.rpm_scale = shift_scale  # the shift schedule's upper end follows the engine's speed range
        self.dtc = DtcManager(capture=self._capture)
        self.cmd = TcmCommand()
        self.powered = False
        self._reset()

    # ------------------------------------------------------------------ state
    def _reset(self) -> None:
        self.gear = 0  # commanded gear
        self.t_run = 0.0
        self.t_since_shift = 10.0
        self.shift_active = 0.0  # seconds left of the current shift's inertia phase
        self.torque_reduction = 0.0  # 0..1 asked of the ECM
        self.tcc = 0.0  # commanded lock-up capacity 0..1
        self.limp = False
        self.in_drive = False  # D, M or R engaged (the ECM adds idle air for the converter load)
        self.kickdown = False
        self._pedal_prev = 0.0
        self.selector = "P"
        self.vss_kmh = 0.0
        self.slip_rpm = 0.0
        self.ratio_measured = 0.0
        self.tft_c = 15.0
        self.tft_start: float | None = None
        self._t_engine_ok = 10.0  # time since the engine last ran (above 450 rpm)
        self._fall_tied = False  # engine and turbine have fallen together since then
        self._checks = {
            "range": _Debounce("P0705", 1.0),
            "tft_lo": _Debounce("P0712", 1.0),
            "tft_hi": _Debounce("P0713", 1.0),
            "tft_perf": _Debounce("P0711", 5.0, 30.0),
            "tss": _Debounce("P0715", 1.5),
            "oss": _Debounce("P0720", 1.5),
            "tcc_off": _Debounce("P0741", 4.0),
            "tcc_on": _Debounce("P0742", 4.0),
            "hot": _Debounce("P0218", 10.0, 30.0),
            **{f"ratio{g}": _Debounce(f"P073{g}", 0.5, 5.0) for g in range(1, 7)},
        }
        self._readings = TcmReadings()

    def _capture(self) -> dict:
        """Freeze frame (generic PIDs the TCM supports in Mode 02)."""
        return {"rpm": self._engine_rpm, "vss": self.vss_kmh, "gear": self.gear, "gear_ratio": self.ratio_measured,
                "tft": self.tft_c}

    _engine_rpm = 0.0

    def power_down(self) -> None:
        if self.powered:
            if self.t_run > 30.0:
                self.dtc.end_trip()
            if self.tft_start is not None and self.tft_c - self.tft_start > 20.0 and self.tft_c > 60.0:
                self.dtc.warmup_cycle()
        self.powered = False
        self._reset()

    # ------------------------------------------------------------------ main step
    def step(self, dt: float, tr: TcmReadings, drv: DriverInputs, key: str, engine_rpm: float, pedal_pct: float,
             engine_running: bool, coolant_c: float = 90.0) -> TcmCommand:
        cmd = self.cmd
        if key not in ("on", KEY_START):
            self.power_down()
            cmd.gear, cmd.park, cmd.tcc, cmd.line_kpa = 0, drv.selector == "P", 0.0, 0.0
            self.torque_reduction = 0.0
            return cmd
        self.powered = True
        self._readings = tr
        self._engine_rpm = engine_rpm
        if engine_running:
            self.t_run += dt
        self.t_since_shift += dt
        self.shift_active = max(0.0, self.shift_active - dt)
        self.tft_c = tr.tft_c
        if self.tft_start is None:
            self.tft_start = tr.tft_c
        self.vss_kmh = oss_to_kmh(tr.oss_rpm)
        rep = self.dtc.report

        # ---- circuit and plausibility checks (before using the signals)
        k = self._checks
        range_bad = k["range"].update(dt, tr.range == "?", rep)
        k["tft_lo"].update(dt, tr.tft_v < 0.1, rep)
        k["tft_hi"].update(dt, tr.tft_v > 4.9, rep)
        tft_bad = tr.tft_v < 0.1 or tr.tft_v > 4.9
        tft = 80.0 if tft_bad else tr.tft_c  # failsafe value
        sol_bad = [not ok for ok in tr.solenoid_ok]
        for code, bad in zip(SOLENOID_CODES, sol_bad):
            if bad:
                rep(code, True)
        engaged = self.gear != 0 and engine_running
        # input speed: signal missing, or no turbine speed although the output turns in an engaged gear
        expect_tss = tr.oss_rpm * AUTO_RATIOS[self.gear] if self.gear > 0 and tr.oss_ok else 0.0
        tss_bad = k["tss"].update(dt, (not tr.tss_ok) or (expect_tss > 600.0 and tr.tss_rpm < 50.0), rep,
                                  testable=engaged and engine_rpm > 600.0)
        oss_bad = k["oss"].update(dt, not tr.oss_ok, rep, testable=engaged and tr.tss_rpm > 800.0 and self.gear > 0)
        self.limp = self.limp or range_bad or tss_bad or oss_bad or any(sol_bad)

        # ---- selector and gear
        sel = tr.range if tr.range != "?" else "D"  # invalid range code: limp home in D (limp gear below)
        self.selector = sel
        prev_gear = self.gear
        if sel in ("P", "N"):
            self.gear = 0
        elif sel == "R":
            # engaging R is refused while rolling (forward) faster than walking pace; once in R it stays
            self.gear = -1 if (self.vss_kmh < 8.0 or self.gear == -1) else 0
        elif self.limp:
            self.gear = LIMP_GEAR  # limp home: one fixed gear, no lock-up, full line pressure
        elif sel == "M":
            want = int(clamp(drv.gear if drv.gear > 0 else max(self.gear, 1), 1, 6))
            self.gear = self._manual_gear(want, tr)
        else:
            self.gear = self._auto_gear(tr, pedal_pct)
        if self.gear != prev_gear and prev_gear > 0 and self.gear > 0:
            up = self.gear > prev_gear
            self.t_since_shift = 0.0
            self.shift_active = cmd.shift_s
            if up:
                self.torque_reduction = clamp(0.25 + 0.004 * pedal_pct, 0.0, 0.7)
        if self.shift_active <= 0.0:
            self.torque_reduction = max(0.0, self.torque_reduction - dt / 0.1)
        self.in_drive = self.gear != 0
        self._pedal_prev = pedal_pct

        # ---- lock-up clutch
        hot = tft > 110.0
        lock_gear = 2 if hot else 3
        want_lock = (
            self.gear >= lock_gear and not self.limp and self.shift_active == 0.0 and self.t_since_shift > 1.0
            and pedal_pct < 70.0 and tr.tss_rpm > 1200.0 and tft > 35.0 and not tr.brake_switch and not self.kickdown
        )
        if want_lock:
            self.tcc = min(1.0, self.tcc + dt / 0.8)
        else:
            self.tcc = max(0.0, self.tcc - dt / 0.15)

        # ---- converter / ratio / temperature monitors
        self.slip_rpm = engine_rpm - tr.tss_rpm
        self.ratio_measured = tr.tss_rpm / tr.oss_rpm if tr.oss_rpm > 50.0 else 0.0
        ok_speeds = tr.tss_ok and tr.oss_ok and not self.limp
        # locked slips 0 (plus a few rpm of sensor noise); open, even a light cruise slips 30+ rpm
        k["tcc_off"].update(dt, self.slip_rpm > 25.0, rep, testable=self.tcc > 0.99 and ok_speeds and engine_running)
        # stuck on: no slip while it should be open under load; or the engine is dragged down to a stall as the
        # car slows (a converter that cannot slip ties the engine to the wheels)
        open_cmd = self.tcc == 0.0 and ok_speeds and self.gear > 0
        k["tcc_on"].update(dt, abs(self.slip_rpm) < 15.0, rep,
                           testable=open_cmd and self.t_since_shift > 1.0 and engine_running and tr.tss_rpm > 600.0
                           and pedal_pct > 5.0)
        # Stall signature of a converter that cannot slip: the engine is dragged down together with the turbine
        # (slip stays near zero all the way down) quickly after a gear engages or as the car stops. When a
        # healthy engine dies, the converter slips: the turbine stays with the car while the engine winds down.
        if engine_running and engine_rpm > 450.0:
            self._t_engine_ok = 0.0
            self._fall_tied = True
        else:
            self._t_engine_ok += dt
            if 100.0 < engine_rpm < 450.0 and abs(self.slip_rpm) >= max(40.0, 0.15 * engine_rpm):
                self._fall_tied = False
        if (open_cmd or (self.gear > 0 and self.tcc < 0.5)) and engine_rpm < 100.0 and self._t_engine_ok < 0.8 \
                and self._fall_tied:
            rep("P0742", True)
            self._fall_tied = False
        # gear ratio: must match the gear from shortly after the commanded shift time on (a slipping clutch makes
        # the shift into its gear take far longer, and lets the engine flare under load once in it)
        for g in range(1, 7):
            testable = (self.gear == g and ok_speeds and self.shift_active == 0.0
                        and self.t_since_shift > cmd.shift_s + 0.2 and tr.oss_rpm > 300.0 and engine_running)
            bad = testable and abs(self.ratio_measured / AUTO_RATIOS[g] - 1.0) > 0.06
            k[f"ratio{g}"].update(dt, bad, rep, testable=testable)
        k["hot"].update(dt, tft > 130.0, rep, testable=not tft_bad)
        # fluid temperature range/performance: reads far colder than the engine coolant once both should be warm
        # (the fluid cooler sits in the radiator)
        k["tft_perf"].update(dt, tr.tft_c < coolant_c - 40.0, rep,
                             testable=not tft_bad and self.t_run > 600.0 and coolant_c > 75.0)

        # ---- outputs
        cmd.gear = self.gear
        cmd.park = sel == "P"
        cmd.shift_s = clamp(0.45 - 0.002 * pedal_pct, 0.25, 0.45)
        cmd.tcc = 0.0 if self.limp else self.tcc
        cmd.line_kpa = 1100.0 if self.limp else (450.0 + 8.0 * pedal_pct if self.gear != 0 else 400.0)
        return cmd

    # ------------------------------------------------------------------ shift logic
    def _in_gear_rpm(self, tr: TcmReadings, gear: int) -> float:
        return tr.oss_rpm * AUTO_RATIOS[gear]

    def _auto_gear(self, tr: TcmReadings, pedal: float) -> int:
        g = self.gear
        if g <= 0:  # N -> D: start in the gear that suits the road speed
            g = 1
            while g < 6 and self._in_gear_rpm(tr, g) > 2500.0:
                g += 1
            self.t_since_shift = 0.0
            return g
        if self.t_since_shift < MIN_SHIFT_GAP_S or self.shift_active > 0.0:
            return g
        # kickdown: the pedal floored quickly drops as many gears as the engine speed allows
        if pedal > 90.0 and self._pedal_prev <= 90.0 and g > 1:
            self.kickdown = True
            best = g
            for cand in range(g - 1, max(0, g - 4), -1):
                if self._in_gear_rpm(tr, cand) < 5600.0 * self.rpm_scale:
                    best = cand
            return best
        if pedal < 80.0:
            self.kickdown = False
        up_rpm, down_rpm = shift_points(pedal)
        if self.rpm_scale != 1.0:  # a slower-revving engine (the diesel) shifts earlier at high pedal
            up_rpm = 1500.0 + (up_rpm - 1500.0) * self.rpm_scale
            down_rpm = 900.0 + (down_rpm - 900.0) * self.rpm_scale
        if (g < 6 and not tr.brake_switch and self._in_gear_rpm(tr, g) > up_rpm
                and self._in_gear_rpm(tr, g + 1) > down_rpm + 150.0):  # no upshift while braking
            return g + 1
        if g > 1 and self._in_gear_rpm(tr, g) < down_rpm:
            return g - 1
        return g

    def _manual_gear(self, want: int, tr: TcmReadings) -> int:
        g = self.gear if self.gear > 0 else 1
        if self.t_since_shift < MIN_SHIFT_GAP_S or self.shift_active > 0.0:
            return g
        if self._in_gear_rpm(tr, g) > self.upshift_rpm and g < 6:
            return g + 1  # protects the engine at the rev limit
        if want < g and self._in_gear_rpm(tr, want) > 6000.0 * self.rpm_scale:
            return g  # refuse a downshift that would over-rev
        if want > g and self._in_gear_rpm(tr, want) < 900.0 and want > 2:
            return g  # nor an upshift that would lug it
        if want != g:
            return g + (1 if want > g else -1)
        return g

    # ------------------------------------------------------------------ OBD view
    @property
    def mil(self) -> bool:
        return self.dtc.mil_on

    def obd_values(self) -> dict:
        d = self.dtc
        n = len(d.confirmed)
        gear_code = {-1: 0x0F, 0: 0x00}.get(self.gear, self.gear)
        return {
            "running": self._engine_rpm > 300.0,
            # PID 01: MIL and code count; comprehensive components supported and complete (spark ignition)
            "mon01": ((0x80 if self.mil else 0x00) | min(n, 0x7F), 0x04, 0x00, 0x00),
            "obd_standard": 0x06,
            "rpm": self._engine_rpm,
            "vss": self.vss_kmh,
            "gear": gear_code,
            "gear_ratio": self.ratio_measured,
            "tft": self.tft_c,
            "dtc_confirmed": tuple(d.confirmed),
            "dtc_pending": tuple(d.pending),
            "dtc_permanent": tuple(d.permanent),
            "freeze_frame": (d.freeze_frame.code, d.freeze_frame.values) if d.freeze_frame else None,
            "mode06": {},
        }
