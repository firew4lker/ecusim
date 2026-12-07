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
    imbalance_v: float = 0.25  # per cell, between modules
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
        self._soc_set = False
        self._readings = HybridReadings()
        self._checks = {
            "iso": _Debounce("P0AA6", 1.0, 30.0),
            "hvil": _Debounce("P0A0A", 0.3, 5.0),
            "t1_lo": _Debounce("P0AC0", 1.0), "t2_lo": _Debounce("P0AC5", 1.0), "t3_lo": _Debounce("P0ACA", 1.0),
            "imbalance": _Debounce("P0A7F", 20.0, 60.0),
            "hot": _Debounce("P0A7E", 10.0, 30.0),
            "fan": _Debounce("P0A81", 5.0),
            "current": _Debounce("P0ABF", 2.0),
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
    def step(self, dt: float, r: HybridReadings, key: str, want_ready: bool) -> None:
        c = self.cal
        if key not in ("on", KEY_START):
            self.power_down()
            return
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
        for i, name in enumerate(("t1_lo", "t2_lo", "t3_lo")):
            k[name].update(dt, not t_ok[i], rep)
        temps = [t for t, ok in zip(r.batt_temp_c, t_ok) if ok] or [45.0]  # all failed: assume warm, limit power
        self.temp_c = max(temps)
        self.fan = clamp((self.temp_c - c.fan_on_c) / (c.fan_full_c - c.fan_on_c), 0.0, 1.0) if self.contactors \
            else 0.0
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

    @property
    def mil(self) -> bool:
        return self.dtc.mil_on
