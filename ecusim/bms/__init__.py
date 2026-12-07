# SPDX-License-Identifier: GPL-3.0-or-later
"""Battery module (BMS) of the hybrid (DESIGN §18.4): state of charge and health, power limits, contactors with
pre-charge, insulation and interlock monitoring, cooling, and (plug-in) charging. A control module of its own on
the diagnostic bus, with its own codes."""

from __future__ import annotations

from dataclasses import dataclass

from ..calib.hybrid import CELL_OCV, HybridSpec
from ..core.signals import KEY_START, HybridReadings
from ..core.tables import Table1D, clamp
from ..ecu.diag.dtc import DtcManager
from ..tcm import _Debounce

_OCV_TO_SOC = Table1D(CELL_OCV.ys, CELL_OCV.xs)


@dataclass
class BmsCal:
    p_discharge_kw: float = 27.0  # pack limits at a mid state of charge and a comfortable temperature
    p_charge_kw: float = 25.0
    soc_min: float = 0.20  # usable window (the HCM keeps well inside it)
    soc_max: float = 0.80
    precharge_s: float = 0.4
    insulation_min_kohm: float = 100.0  # below this: isolation fault, the contactors stay open
    fan_on_c: float = 33.0
    fan_full_c: float = 45.0
    imbalance_v: float = 0.05  # per cell, between modules (a whole module ≈ 0.75 V)
    temp_spread_c: float = 15.0


HYBRID_BMS = BmsCal()
PLUGIN_BMS = BmsCal(p_discharge_kw=85.0, p_charge_kw=55.0, soc_min=0.10, soc_max=0.97, fan_on_c=30.0,
                    fan_full_c=40.0)


class BMS:
    def __init__(self, spec: HybridSpec, cal: BmsCal | None = None) -> None:
        self.spec = spec
        self.cal = cal or (PLUGIN_BMS if spec.plug_in else HYBRID_BMS)
        self.dtc = DtcManager(capture=self._capture)
        self.soc = spec.soc_initial
        self.soh = 1.0
        self.charge_target = self.cal.soc_max  # plug-in: charge up to here (the "charge to" setting)
        self.powered = False
        self._reset()

    def _reset(self) -> None:
        self.contactors = False
        self.precharge = False
        self.ready = False
        self._pre_t = 0.0
        self.p_dis_max = 0.0
        self.p_chg_max = 0.0
        self.fan = 0.0
        self.temp_c = 15.0
        self.fault_shutdown = False
        self._t_on = 0.0
        self.charging = False
        self.charge_w = 0.0
        self._fan_test_until = 0.0
        self._soc_set = False
        self._readings = HybridReadings()
        self._checks = {
            "iso": _Debounce("P0AA6", 1.0, 30.0),
            "hvil": _Debounce("P0A0A", 0.3, 5.0),
            # temperature sensor circuits: low (shorted, reads hot) / high (open, reads cold)
            **{f"t{i}_lo": _Debounce("P0A9D", 1.0) for i in range(3)},
            **{f"t{i}_hi": _Debounce("P0A9E", 1.0) for i in range(3)},
            "t_range": _Debounce("P0A9C", 10.0, 30.0),
            "imbalance": _Debounce("P0A80", 20.0, 60.0),  # voltage difference between modules: replace pack
            "hot": _Debounce("P0A7E", 10.0, 30.0),
            "fan": _Debounce("P0A81", 5.0),
            "current": _Debounce("P0ABF", 2.0),
            "pilot": _Debounce("P0CF4", 5.0),  # plug-in: control pilot signal implausible
            "charger": _Debounce("P0D27", 10.0),  # plug-in: battery charger A input voltage too low
        }

    def _capture(self) -> dict:
        r = self._readings
        return {"soc": self.soc * 100.0, "batt_v": r.batt_v_cells, "batt_a": r.batt_a, "batt_temp": self.temp_c}

    def power_down(self) -> None:
        if self.powered and self._t_on > 30.0:
            self.dtc.end_trip()
        self.powered = False
        soc, soh = self.soc, self.soh
        self._reset()
        self.soc, self.soh = soc, soh

    # ------------------------------------------------------------------ main step
    def step(self, dt: float, r: HybridReadings, key: str, want_ready: bool, charger_kw: float = 0.0) -> None:
        c = self.cal
        plugged = self.spec.plug_in and r.plug_state != "none"
        if key not in ("on", KEY_START):
            if plugged and not self.fault_shutdown:
                self._charge(dt, r, charger_kw)
                k = self._checks
                k["pilot"].update(dt, r.plug_state == "no_pilot", self.dtc.report)
                # charging asked for, contactors closed, but no current flows in: the charger delivers nothing
                k["charger"].update(dt, self.charge_w > 500.0 and r.batt_a > -0.5, self.dtc.report,
                                    testable=self.contactors)
                return
            self.charge_w = 0.0
            self.power_down()
            return
        self.charging = False
        self.charge_w = 0.0
        self.powered = True
        self._t_on += dt
        self._readings = r
        rep = self.dtc.report
        k = self._checks
        cells = self.spec.cells

        # ---- state of charge: from the resting voltage at power-up, then by counting the current
        if not self._soc_set:
            self.soc = clamp(_OCV_TO_SOC(r.batt_v_cells / cells), 0.0, 1.0)
            self._soc_set = True
        cap = self.spec.cell_ah * self.soh
        self.soc = clamp(self.soc - r.batt_a * dt / (3600.0 * cap), 0.0, 1.0)

        # ---- temperatures (three sensors), cooling fan
        t_ok = [0.1 < v < 4.9 for v in r.batt_temp_v]
        for i, v in enumerate(r.batt_temp_v):
            k[f"t{i}_lo"].update(dt, v <= 0.1, rep)
            k[f"t{i}_hi"].update(dt, v >= 4.9, rep)
        temps = [t for t, ok in zip(r.batt_temp_c, t_ok) if ok] or [45.0]  # all failed: assume warm, limit power
        self.temp_c = max(temps)
        k["t_range"].update(dt, len(temps) > 1 and max(temps) - min(temps) > c.temp_spread_c, rep)
        self.fan = clamp((self.temp_c - c.fan_on_c) / (c.fan_full_c - c.fan_on_c), 0.0, 1.0) if self.contactors \
            else 0.0
        if self.contactors and self._t_on < self._fan_test_until:
            self.fan = max(self.fan, 0.5)  # short self-test of the fan after READY
        k["fan"].update(dt, not r.fan_ok, rep, testable=self.fan > 0.3)
        k["hot"].update(dt, self.temp_c > 55.0, rep)

        # ---- safety: insulation and the interlock loop; a fault opens the contactors
        iso_bad = k["iso"].update(dt, r.insulation_kohm < c.insulation_min_kohm, rep)
        hvil_bad = k["hvil"].update(dt, not r.hvil_ok, rep)
        self.fault_shutdown = iso_bad or hvil_bad

        # ---- module balance: a drifting or aged module shows as a voltage spread between modules
        per_cell = [v / (cells / self.spec.modules) for v in r.module_v]
        spread = max(per_cell) - min(per_cell)
        k["imbalance"].update(dt, spread > c.imbalance_v, rep, testable=self.contactors)
        # state of health: an aged pack shows more voltage sag per amp than a new one (learned slowly)
        if self.contactors and abs(r.batt_a) > 15.0:
            r_meas = (cells * CELL_OCV(self.soc) - r.batt_v_cells) / r.batt_a
            r_new = cells * self.spec.cell_r_ohm * (1.0 if self.temp_c >= 25.0 else
                                                   2.718 ** ((25.0 - self.temp_c) / 22.0))
            soh = clamp(1.0 - 0.5 * (r_meas / r_new - 1.0), 0.0, 1.0)
            self.soh += (soh - self.soh) * min(1.0, dt / 30.0)
        if self.soh < 0.55:
            rep("P0A7F", True)  # pack deterioration (resistance grown, capacity lost)

        # ---- current sensor plausibility: the pack's voltage moves with current; a dead sensor reads nothing
        sag = (r.batt_v_cells - cells * CELL_OCV(self.soc))
        k["current"].update(dt, abs(r.batt_a) < 0.5 and abs(sag) > 0.03 * cells, rep, testable=self.contactors)

        # ---- contactors: pre-charge the inverter capacitors first, then close the main contactors
        if want_ready and not self.fault_shutdown and r.aux_v > 9.0:
            if not self.contactors:
                self.precharge = True
                self._pre_t += dt
                if self._pre_t >= c.precharge_s:
                    self.contactors = True
                    self.precharge = False
                    self._fan_test_until = self._t_on + 6.0
        else:
            self.contactors = False
            self.precharge = False
            self._pre_t = 0.0
        self.ready = self.contactors

        # ---- power limits for the HCM: lower when nearly empty / full, cold or hot
        f_temp = clamp((self.temp_c + 20.0) / 35.0, 0.15, 1.0) * clamp((60.0 - self.temp_c) / 10.0, 0.0, 1.0)
        f_dis = clamp((self.soc - c.soc_min) / 0.08, 0.0, 1.0)
        f_chg = clamp((c.soc_max - self.soc) / 0.05, 0.0, 1.0)
        self.p_dis_max = c.p_discharge_kw * 1000.0 * f_temp * f_dis if self.contactors else 0.0
        self.p_chg_max = c.p_charge_kw * 1000.0 * f_temp * f_chg if self.contactors else 0.0

    def _charge(self, dt: float, r: HybridReadings, charger_kw: float) -> None:
        """Plug-in charging with the car switched off: the BMS wakes up, closes the contactors and asks the
        charger for power, tapering near full."""
        c = self.cal
        self.powered = True
        self._readings = r
        if not self._soc_set:
            self.soc = clamp(_OCV_TO_SOC(r.batt_v_cells / self.spec.cells), 0.0, 1.0)
            self._soc_set = True
        cap = self.spec.cell_ah * self.soh
        self.soc = clamp(self.soc - r.batt_a * dt / (3600.0 * cap), 0.0, 1.0)
        temps = [t for t, v in zip(r.batt_temp_c, r.batt_temp_v) if 0.1 < v < 4.9] or [45.0]
        self.temp_c = max(temps)
        full = self.soc >= self.charge_target
        self.charging = not full and r.plug_state in ("connected", "charging")
        if self.charging:
            if not self.contactors:
                self._pre_t += dt
                if self._pre_t >= c.precharge_s:
                    self.contactors = True
            taper = clamp((c.soc_max - self.soc) / 0.05, 0.05, 1.0)
            f_temp = clamp((self.temp_c - 0.0) / 15.0, 0.2, 1.0) * clamp((50.0 - self.temp_c) / 10.0, 0.0, 1.0)
            self.charge_w = charger_kw * 1000.0 * taper * f_temp if self.contactors else 0.0
        else:
            self.contactors = False
            self._pre_t = 0.0
            self.charge_w = 0.0
        self.fan = clamp((self.temp_c - c.fan_on_c) / (c.fan_full_c - c.fan_on_c), 0.0, 1.0) if self.contactors \
            else 0.0
        self.ready = False

    @property
    def mil(self) -> bool:
        return self.dtc.mil_on

    def obd_values(self) -> dict:
        """What the BMS answers on the diagnostic bus (DESIGN §18.5)."""
        d = self.dtc
        return {
            "running": self.contactors,
            "mon01": ((0x80 if self.mil else 0x00) | min(len(d.confirmed), 0x7F), 0x04, 0x00, 0x00),
            "obd_standard": 0x06,
            "batt_life": self.soh * 100.0,
            "dtc_confirmed": tuple(d.confirmed),
            "dtc_pending": tuple(d.pending),
            "dtc_permanent": tuple(d.permanent),
            "freeze_frame": (d.freeze_frame.code, d.freeze_frame.values) if d.freeze_frame else None,
            "mode06": {},
        }
