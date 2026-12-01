# SPDX-License-Identifier: GPL-3.0-or-later
"""Diesel ECU input processing: circuit range checks, plausibility, failsafes (DESIGN §17.4, §17.7).

Like the petrol ``InputProcessor``: the ECU controls with the validated readings, scan tools see the raw ones.
"""

from __future__ import annotations

import dataclasses
from typing import TYPE_CHECKING

from ...core.signals import Readings
from ...core.tables import clamp
from ...sensors import transfer as tf
from ..cal import Calibration
from ..inputs import Check

if TYPE_CHECKING:
    from .ecm import DieselECM

EGT_CODES = (("P0545", "P0546"), ("P2032", "P2033"), ("P242C", "P242D"))


class DieselInputs:
    def __init__(self, cal: Calibration) -> None:
        self.cal = cal
        self.reset()

    def reset(self) -> None:
        c = Check
        self.checks = {
            "maf_lo": c("P0102"), "maf_hi": c("P0103"), "maf_rat": c("P0101", 10.0, 10.0),
            "boost_lo": c("P0237"), "boost_hi": c("P0238"), "boost_rat": c("P0236", 2.0, 5.0),
            "ect_lo": c("P0117"), "ect_hi": c("P0118"),
            "iat_lo": c("P0112"), "iat_hi": c("P0113"),
            "charge_lo": c("P0097"), "charge_hi": c("P0098"),
            "appd_lo": c("P2122", 0.1), "appd_hi": c("P2123", 0.1),
            "appe_lo": c("P2127", 0.1), "appe_hi": c("P2128", 0.1),
            "app_corr": c("P2138", 0.2),
            "rail_lo": c("P0192", 0.2), "rail_hi": c("P0193", 0.2), "rail_rat": c("P0191", 2.0, 5.0),
            "fuelt_lo": c("P0182"), "fuelt_hi": c("P0183"),
            "dp_lo": c("P2454", 1.0), "dp_hi": c("P2455", 1.0), "dp_rat": c("P2453", 5.0, 10.0),
            **{f"egt{i}_lo": c(EGT_CODES[i][0], 1.0) for i in range(3)},
            **{f"egt{i}_hi": c(EGT_CODES[i][1], 1.0) for i in range(3)},
            "egrpos_lo": c("P0405", 0.5), "egrpos_hi": c("P0406", 0.5), "egr_drv": c("P0403", 0.5),
            "vgt_drv": c("P0045", 0.5), "vgt_track": c("P2563", 2.0, 5.0),
            "meter_drv": c("P0001", 0.5),
            "glow_module": c("P0380", 0.5),
            **{f"glow{i}": c(f"P067{i + 1}", 1.0) for i in range(4)},
            "wb_circ": c("P0130", 1.0), "wb_heat": c("P0030", 2.0),
            "cmp": c("P0340", 1.0), "fan": c("P0480", 2.0), "vss": c("P0500", 8.0, 20.0),
            "level": c("P0461", 1.0, 60.0), "level_circ": c("P0461", 1.0),
            **{f"inj{i}": c(f"P020{i + 1}", 0.5) for i in range(4)},
        }
        self.ckp_check = Check("P0335", 2.0)
        self.maf_failed = self.boost_failed = self.ect_failed = self.iat_failed = False
        self.rail_failed = self.dp_failed = self.wb_failed = self.cmp_failed = False
        self.egt_failed = [False, False, False]
        self.egr_pos_failed = False
        self.app_failed = False
        self.app_scale = 1.0
        self.tps_limp = False  # petrol name kept for shared code: reduced power from the pedal
        self.knock_failed = False
        self.dead_cyl = [False] * 4
        self.coil_cut = [False] * 4
        self.ect_model: float | None = None
        self.ect_stuck_ref: tuple[float, float] | None = None
        self.ect_stuck_t = 0.0
        self.koeo_s = 0.0
        self.fuel_used_g = 0.0
        self.level_ref: float | None = None
        self.raw = Readings()

    @property
    def epc(self) -> bool:
        return self.app_failed or self.app_scale < 1.0

    def process(self, dt: float, r: Readings, ecm: "DieselECM", key: str) -> Readings:  # noqa: C901
        self.raw = r
        rep = ecm.diag.dtc.report
        k = self.checks
        running = ecm.mode == "run"
        v = dataclasses.replace(r)
        stopped = r.rpm < 5.0 and ecm.mode == "koeo"
        self.koeo_s = self.koeo_s + dt if stopped else 0.0

        # ---- MAF
        maf_bad = k["maf_lo"].update(dt, r.maf_v < 0.2, rep) | k["maf_hi"].update(dt, r.maf_v > 4.8, rep)
        self.maf_failed = maf_bad
        # MAF vs the cylinder-filling model while the EGR valve is closed (the only time they must agree)
        boost_bad = k["boost_lo"].update(dt, r.map_v < 0.2, rep) | k["boost_hi"].update(dt, r.map_v > 4.8, rep)
        self.boost_failed = boost_bad
        if running and not maf_bad and not boost_bad and r.egr_pos < 0.03 and ecm.act.egr_cmd < 0.02 \
                and r.rpm > 1200.0 and abs(ecm.boost_rate) < 5.0 and ecm.t_run > 10.0:
            model = ecm.cyl_flow_model(r.rpm, r.map_kpa, r.charge_c)
            ratio = r.maf_gps / model if model > 5.0 else 1.0
            k["maf_rat"].update(dt, ratio < 0.75 or ratio > 1.3, rep)
        if boost_bad:
            v.map_kpa = ecm.baro_kpa  # no boost reading: assume none (the VGT goes to its safe position)
        # Boost sensor vs barometric with the engine stopped
        if self.koeo_s > 2.0 and not boost_bad:
            k["boost_rat"].update(dt, abs(r.map_kpa - ecm.baro_sensor_kpa) > self.cal.BARO_SENSOR_TOL_KPA, rep)

        # ---- temperatures
        ect_bad = k["ect_lo"].update(dt, r.ect_v < 0.1, rep) | k["ect_hi"].update(dt, r.ect_v > 4.9, rep)
        iat_bad = k["iat_lo"].update(dt, r.iat_v < 0.1, rep) | k["iat_hi"].update(dt, r.iat_v > 4.9, rep)
        chg_bad = k["charge_lo"].update(dt, r.charge_v < 0.1, rep) | k["charge_hi"].update(dt, r.charge_v > 4.9, rep)
        self.ect_failed, self.iat_failed = ect_bad, iat_bad
        if self.ect_model is None:
            self.ect_model = r.iat_c if not iat_bad else 20.0
        if running:
            q = ecm.fuel.injected_gps * 43.0e3 * self.cal.ECT_MODEL_FUEL_FRACTION
            self.ect_model += dt * (q - 15.0 * (self.ect_model - ecm.ambient_est_c)) / self.cal.ECT_MODEL_HEAT_J_K
            self.ect_model = min(self.ect_model, 90.0)
        if ect_bad:
            v.ect_c = self.ect_model
        # ECT stuck (P0116): after a cold start the model has warmed 25 °C but the sensor has not moved
        if running and not ect_bad and ecm.ect_start < 50.0 and self.ect_stuck_t < 1e9:
            if self.ect_stuck_ref is None:
                self.ect_stuck_ref = (r.ect_c, self.ect_model)
            ect0, model0 = self.ect_stuck_ref
            if abs(r.ect_c - ect0) > 3.0:
                rep("P0116", False)
                self.ect_stuck_t = 1e9
            elif self.ect_model - model0 > 25.0:
                rep("P0116", True)
                self.ect_stuck_t = 1e9
        if iat_bad:
            v.iat_c = 25.0
        if chg_bad:
            v.charge_c = 40.0
        ft_bad = k["fuelt_lo"].update(dt, r.fuel_temp_v < 0.1, rep) | k["fuelt_hi"].update(dt, r.fuel_temp_v > 4.9, rep)
        if ft_bad:
            v.fuel_temp_c = 40.0

        # ---- accelerator pedal (dual track 2:1), as on the petrol
        d_bad = k["appd_lo"].update(dt, r.app_d_v < 0.3, rep) | k["appd_hi"].update(dt, r.app_d_v > 4.8, rep)
        e_bad = k["appe_lo"].update(dt, r.app_e_v < 0.15, rep) | k["appe_hi"].update(dt, r.app_e_v > 4.8, rep)
        app_corr = k["app_corr"].update(dt, abs(r.app_d_v - 2.0 * r.app_e_v) > 0.3, rep,
                                        testable=not (d_bad or e_bad))
        pd = clamp(tf.v_to_app_d(r.app_d_v), 0.0, 1.0)
        pe = clamp(tf.v_to_app_e(r.app_e_v), 0.0, 1.0)
        if d_bad and e_bad:
            pedal, self.app_failed, self.app_scale = 0.0, True, 0.0
        elif d_bad or e_bad or app_corr:
            good = pe if d_bad else pd if e_bad else min(pd, pe)
            pedal, self.app_failed, self.app_scale = min(good, 0.4), False, 0.4
        else:
            pedal, self.app_failed, self.app_scale = pd, False, 1.0
        v.app_d_pct = 15.0 + 72.0 * pedal

        # ---- rail pressure sensor
        rail_bad = k["rail_lo"].update(dt, r.rail_v < 0.25, rep) | k["rail_hi"].update(dt, r.rail_v > 4.8, rep)
        self.rail_failed = rail_bad
        if self.koeo_s > 30.0 and not rail_bad:  # long after a stop the rail has bled down to almost nothing
            k["rail_rat"].update(dt, r.rail_bar > 60.0, rep)
        if rail_bad:
            v.rail_bar = ecm.rail_set  # failsafe: open-loop metering, reduced power

        # ---- DPF differential pressure sensor
        dp_bad = k["dp_lo"].update(dt, r.dpf_dp_v < 0.25, rep) | k["dp_hi"].update(dt, r.dpf_dp_v > 4.8, rep)
        self.dp_failed = dp_bad
        flow = ecm.exhaust_flow_m3s(r)
        if not dp_bad:
            if self.koeo_s > 5.0:
                k["dp_rat"].update(dt, abs(r.dpf_dp_kpa) > 1.5, rep)  # no flow: no differential pressure
            elif running and flow > self.cal.DPF_DP_MIN_FLOW_M3S:
                k["dp_rat"].update(dt, r.dpf_dp_kpa < 0.3, rep)  # pipe off: nothing however much flows
        if dp_bad or k["dp_rat"].active:
            self.dp_failed = True

        # ---- exhaust temperatures
        for i in range(3):
            lo = k[f"egt{i}_lo"].update(dt, r.egt_v[i] < 0.2, rep)
            hi = k[f"egt{i}_hi"].update(dt, r.egt_v[i] > 4.8, rep)
            self.egt_failed[i] = lo or hi
            if lo or hi:
                v.egt_c = list(v.egt_c)
                v.egt_c[i] = ecm.egt_model(i)

        # ---- actuators: driver stages and position feedback
        k["egr_drv"].update(dt, not r.egr_ok, rep, testable=ecm.mode in ("run", "koeo"))
        egr_lo = k["egrpos_lo"].update(dt, r.egr_pos_v < 0.2, rep)
        egr_hi = k["egrpos_hi"].update(dt, r.egr_pos_v > 4.8, rep)
        self.egr_pos_failed = egr_lo or egr_hi
        k["vgt_drv"].update(dt, not r.vgt_ok, rep, testable=ecm.mode in ("run", "koeo"))
        k["vgt_track"].update(dt, abs(r.vgt_pos - ecm.act.vgt_cmd) > 0.15, rep, testable=running and r.vgt_ok)
        k["meter_drv"].update(dt, not r.metering_ok, rep, testable=ecm.mode in ("run", "koeo", "crank"))

        # ---- glow plugs: the glow-plug module reports each plug while it is powered
        glowing = ecm.act.glow
        k["glow_module"].update(dt, not r.glow_module_ok, rep, testable=glowing)
        for i in range(4):
            k[f"glow{i}"].update(dt, not r.glow_ok[i], rep, testable=glowing and r.glow_module_ok)

        # ---- O2 sensor, cam, crank, fan, VSS, fuel level, injectors
        wb_circ = k["wb_circ"].update(dt, not r.wb_signal_ok, rep, testable=running)
        wb_heat = k["wb_heat"].update(dt, not r.wb_heater_ok, rep, testable=ecm.act.wb_heater)
        self.wb_failed = wb_circ or wb_heat
        self.cmp_failed = k["cmp"].update(dt, not r.cmp_ok, rep, testable=r.rpm > 300.0)
        self.ckp_check.update(dt, r.rpm < 1.0, rep, testable=r.cam_active)
        k["fan"].update(dt, not r.fan_ok, rep, testable=ecm.act.fan > 0)
        k["vss"].update(dt, r.vss_kmh < 2.0, rep,
                        testable=running and r.rpm > self.cal.VSS_TEST_MIN_RPM and ecm.load_rel > self.cal.VSS_TEST_MIN_LOAD
                        and not r.clutch_switch and not r.neutral_switch
                        and (ecm.gearbox != "automatic" or ecm.drive_engaged))
        k["level_circ"].update(dt, r.fuel_level_v < 0.2 or r.fuel_level_v > 4.8, rep)
        if running:
            self.fuel_used_g += ecm.fuel.injected_gps * dt
            if self.level_ref is None:
                self.level_ref = r.fuel_level_pct
            if self.fuel_used_g > 3000.0:
                k["level"].update(1.0, abs(r.fuel_level_pct - self.level_ref) < 1.0, rep)
                self.fuel_used_g = 0.0
                self.level_ref = r.fuel_level_pct
        for i in range(4):
            self.dead_cyl[i] = k[f"inj{i}"].update(dt, not r.injector_ok[i], rep, testable=running)
        return v
