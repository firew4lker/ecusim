# SPDX-License-Identifier: GPL-3.0-or-later
"""The 1.6 L common-rail turbo diesel (true state): combustion, common rail, variable-geometry turbo, EGR,
oxidation catalyst + DPF, glow plugs (DESIGN §17.3). The ECU never reads this directly."""

from __future__ import annotations

import math
import random

from ..calib.diesel import DIESEL_SPEC, DieselSpec, fmep_diesel_bar
from ..core.signals import Actuators, DriverInputs, Environment
from ..core.tables import clamp, lowpass_alpha
from .air import R_AIR, _illinois, psi
from .electrical import Electrical
from .engine import RPM_PER_RADS, TWO_PI
from .thermal import Thermal
from .vehicle import Vehicle

CP_AIR = 1005.0
CP_EXH = 1150.0
SOOT_HEAT_J_PER_G = 32000.0


def _exp_ratio(pr: float) -> float:
    """1 - pr^((γ-1)/γ) for exhaust gas (γ ≈ 1.33): the share of enthalpy an ideal turbine extracts."""
    return 1.0 - pr ** 0.248


# ====================================================================== combustion
class DieselEngineCore:
    """Same interface as the petrol ``EngineCore`` where the driveline, sensors and sound read it."""

    def __init__(self, spec: DieselSpec, rng: random.Random):
        self.spec = spec
        self.rng = rng
        self.omega = 0.0
        self.revs = 0.0
        self.lambda_comb = [9.99] * 4
        self.misfire = [0.0] * 4
        self.cyl_strength = [0.0] * 4
        self.cyl_work = [0.0] * 4  # J per cycle per cylinder (cylinder balance)
        self.torque_ind = self.torque_brake = self.torque_friction = self.torque_pump = 0.0
        self.torque_starter = self.torque_net = 0.0
        self.fuel_burned = 0.0  # kg/s burned in the cylinders
        self.fuel_unburned = 0.0  # kg/s of injected fuel that did not burn (misfire, too little air)
        self.friction_power = 0.0
        self.load_rel = 0.0  # injected quantity / 50 mg
        self.exh_frac = 0.34  # share of the fuel energy leaving with the exhaust
        self.soot_gps = 0.0  # engine-out soot
        self.clatter = 0.0  # combustion noise for the sound (cold, no pilot, advanced timing)
        self.knock_intensity = 0.0  # petrol knock: none
        self.misfire_fueled_mean = 0.0
        self.t_comp_k = [300.0] * 4  # compression temperature, for ignition
        self.wall_warm = 0.0  # 0..1 cylinder walls warmed by combustion (fast, ~30 s)
        # Fault hooks (petrol hooks kept so shared code can read them)
        self.compression = [1.0] * 4
        self.coil_failed = [False] * 4
        self.plug_wear = [0.0] * 4
        self.misfire_fault = [0.0] * 4

    @property
    def rpm(self) -> float:
        return self.omega * RPM_PER_RADS

    def step(self, dt: float, cyl_air: float, inert_frac: float, fuel_mg: list[float], soi_deg: float,
             t2_k: float, glow_c: list[float], coolant_c: float, oil_c: float, p2: float, p3: float,
             starter_on: bool, vbatt: float, accessory_nm: float, key_on: bool) -> None:
        s = self.spec
        omega = self.omega
        rpm = omega * RPM_PER_RADS
        cycles = rpm / 120.0
        warm = clamp((coolant_c - 20.0) / 70.0, 0.0, 1.0)
        air_cyl = (cyl_air / 4.0) / cycles if cycles > 0.1 else 0.0  # kg per cylinder per cycle
        o2_air = air_cyl * (1.0 - inert_frac)
        firing_possible = key_on and rpm > 60.0
        fired = 0.0
        if firing_possible and any(f > 0.0 for f in fuel_mg) and rpm > 400.0:
            self.wall_warm += (1.0 - self.wall_warm) * lowpass_alpha(dt, 30.0)
        elif starter_on and rpm > 60.0:
            # cranking: compression heats the cylinder walls a little
            self.wall_warm += (0.5 - self.wall_warm) * lowpass_alpha(dt, 20.0)
        else:
            self.wall_warm += (0.0 - self.wall_warm) * lowpass_alpha(dt, 120.0)
        n_poly = 1.22 + 0.10 * max(warm, self.wall_warm * 0.8) + 0.06 * clamp(rpm / 800.0, 0.0, 1.0)
        t_base = t2_k * s.compression_ratio ** (n_poly - 1.0)
        soi_opt = 4.0 + 2.5 * rpm / 1000.0
        f_timing = max(0.5, 1.0 - 0.0035 * (soi_deg - soi_opt) ** 2)
        power = 0.0
        burned = unburned = 0.0
        work = [0.0] * 4
        q_total = sum(fuel_mg) / 4.0
        self.load_rel = q_total / 50.0
        f_load = 0.86 + 0.14 * clamp(q_total / 15.0, 0.0, 1.0)
        eta = s.eta_ind_peak * f_timing * f_load * (0.94 + 0.06 * warm)
        lam_sum = 0.0
        for i in range(4):
            fuel = fuel_mg[i] * 1.0e-6  # kg per cycle
            glow = clamp((glow_c[i] - 300.0) / 700.0, 0.0, 1.0)
            t_comp = t_base * (0.85 + 0.15 * self.compression[i]) + 160.0 * glow
            self.t_comp_k[i] = t_comp
            if not firing_possible or fuel <= 0.0:
                self.lambda_comb[i] = 9.99
                self.misfire[i] = 0.0
                self.cyl_strength[i] = 0.0
                if fuel > 0.0:
                    unburned += fuel * cycles
                continue
            p_fire = clamp((t_comp - 545.0) / 50.0, 0.0, 1.0)
            mis = clamp(1.0 - p_fire + self.misfire_fault[i], 0.0, 1.0)
            lam = min(9.99, o2_air / (fuel * s.afr_stoich)) if fuel > 0.0 else 9.99
            f_lam = 1.0 if lam >= 1.5 else max(0.0, 0.78 + 0.44 * (lam - 1.0)) if lam >= 1.0 else 0.78 * lam
            b = min(fuel, o2_air / s.afr_stoich) * (1.0 - mis) * (0.6 + 0.4 * self.compression[i])
            w = b * s.lhv_j_per_kg * eta * f_lam
            work[i] = w
            power += w * cycles
            burned += b * cycles
            unburned += (fuel - b) * cycles
            fired += 1.0 - mis
            self.lambda_comb[i] = lam
            lam_sum += lam
            self.misfire[i] = mis
            self.cyl_strength[i] = clamp(0.15 + fuel_mg[i] / 30.0, 0.0, 1.3) * (1.0 - mis)  # sound
        self.cyl_work = work
        self.fuel_burned = burned
        self.fuel_unburned = unburned
        fueled = [f > 0.0 for f in fuel_mg]
        self.misfire_fueled_mean = sum(self.misfire[i] for i in range(4) if fueled[i]) / 4.0

        lam_avg = lam_sum / max(1, sum(fueled)) if any(fueled) else 9.99
        smoke = clamp((1.45 - lam_avg) / 0.35, 0.0, 2.0)
        self.soot_gps = s.soot_per_fuel * burned * 1000.0 * (1.0 + 25.0 * smoke * smoke) * (1.0 + 0.8 * inert_frac)
        self.exh_frac = clamp(0.33 + 0.06 * self.load_rel + 0.012 * (soi_opt - soi_deg), 0.25, 0.6)
        self.clatter = (clamp(1.0 - warm, 0.0, 1.0) * 0.6 + 0.4) * clamp(1.0 - self.load_rel, 0.2, 1.0) \
            if fired > 0.0 else 0.0

        t_ind = power / max(omega, 10.0)
        if t_ind > 0.0:
            t_ind *= 1.0 + self.rng.gauss(0.0, 0.01 + 0.02 * (1.0 - warm))
        self.torque_ind = t_ind
        vd_4pi = s.displacement_m3 / (4.0 * math.pi)
        oil_fac = 1.0 + 0.5 * clamp((90.0 - oil_c) / 105.0, 0.0, 1.2)
        moving = clamp(omega / 2.0, 0.0, 1.0)
        t_fric = fmep_diesel_bar(rpm) * 1.0e5 * oil_fac * vd_4pi * moving
        t_fric += s.compression_loss_nm * moving * clamp((500.0 - rpm) / 300.0, 0.0, 1.0)
        t_pump = (p3 - p2) * vd_4pi * clamp(omega / 10.0, 0.0, 1.0)
        self.torque_friction = t_fric
        self.torque_pump = t_pump
        self.friction_power = t_fric * omega
        if starter_on:
            noload = s.starter_noload_rpm / RPM_PER_RADS
            t_st = s.starter_stall_nm * (vbatt / 12.0) * max(0.0, 1.0 - omega / noload)
        else:
            t_st = 0.0
        self.torque_starter = t_st
        self.torque_brake = t_ind - t_fric - t_pump - accessory_nm * moving
        self.torque_net = self.torque_brake + t_st

    def set_speed(self, omega: float, dt: float) -> None:
        self.omega = max(0.0, omega)
        self.revs += self.omega * dt / TWO_PI


# ====================================================================== common rail
class CommonRail:
    def __init__(self, spec: DieselSpec):
        self.spec = spec
        self.p_pa = 0.0
        self.pump_flow = 0.0  # m³/s delivered into the rail
        self.pump_torque = 0.0
        # Fault hooks
        self.pump_health = 1.0  # weak high-pressure pump
        self.metering_stuck: float | None = None
        self.injector_leak = [0.0, 0.0, 0.0, 0.0]  # extra leak-back per injector, 0..1 (1 = very bad)
        self.leak_m3s = 0.0  # external leak (pipe / injector body)

    @property
    def bar(self) -> float:
        return self.p_pa / 1.0e5

    def step(self, dt: float, rpm: float, metering: float, pcv: float, inj_m3s: float, key_on: bool) -> None:
        s = self.spec
        meter = clamp(metering if key_on else 0.0, 0.0, 1.0) if self.metering_stuck is None else self.metering_stuck
        q_pump = s.pump_m3_per_rev * rpm / 60.0 * meter * self.pump_health
        # a little delivery even with the metering valve shut (zero-delivery leakage), more at speed
        q_pump += s.pump_m3_per_rev * rpm / 60.0 * 0.01
        p = self.p_pa
        leak_k = s.rail_leak_m3_per_pa_s * (1.0 + 6.0 * sum(self.injector_leak))
        q_pcv = s.pcv_flow_k * clamp(pcv if key_on else 1.0, 0.0, 1.0) * math.sqrt(max(p, 0.0))
        q_pcv += s.pcv_flow_k * 0.01 * math.sqrt(max(p, 0.0))  # the valve's own leakage, and relief when off
        k = s.fuel_bulk_modulus_pa / s.rail_volume_m3
        # implicit in the pressure-proportional terms (stiff at high pressure)
        net_const = q_pump - inj_m3s
        p_new = (p + dt * k * net_const) / (1.0 + dt * k * leak_k)
        p_new -= dt * k * (q_pcv + self.leak_m3s * clamp(p / 5.0e7, 0.0, 1.0))
        self.p_pa = clamp(p_new, 0.0, s.rail_max_pa)
        self.pump_flow = q_pump
        omega = rpm / RPM_PER_RADS
        self.pump_torque = self.p_pa * q_pump / 0.85 / omega if omega > 5.0 else 0.0


# ====================================================================== air path
class DieselAir:
    """Compressor, intercooler, intake throttle, intake manifold, EGR, exhaust manifold, VGT turbine."""

    def __init__(self, spec: DieselSpec, baro_pa: float, ambient_k: float):
        self.spec = spec
        self.p2 = baro_pa  # boost (intake manifold) pressure
        self.t2_k = ambient_k
        self.t_ic_k = ambient_k
        self.t_comp_k = ambient_k
        self.p3 = baro_pa  # exhaust manifold (before the turbine)
        self.t3_k = ambient_k
        self.p4 = baro_pa  # after the turbine (DOC / DPF inlet)
        self.t4_k = ambient_k
        self.t_egr_k = ambient_k
        self.turbo_omega = 0.0
        self.vgt = 0.0
        self.egr = 0.0
        self.throttle = 1.0
        self.air_flow = 0.0  # kg/s fresh air (what the MAF sees)
        self.cyl_flow = 0.0
        self.egr_flow = 0.0
        self.turb_flow = 0.0
        self.leak_flow = 0.0
        self.inert_frac = 0.0  # burned gas share of the cylinder charge (from EGR)
        self.p_comp = 0.0
        self.p_turb = 0.0
        # Fault hooks
        self.boost_leak_cda_m2 = 0.0
        self.vgt_stuck: float | None = None
        self.vgt_sticky = 0.0  # 0..1 sooted vanes: slow and hesitant
        self.egr_stuck: float | None = None
        self.filter_restriction = 1.0

    @property
    def turbo_rpm(self) -> float:
        return self.turbo_omega * RPM_PER_RADS

    @property
    def throttle_flow(self) -> float:  # MAF compatibility with the petrol air path
        return self.air_flow

    @property
    def map_pa(self) -> float:
        return self.p2

    def _compressor(self, p2: float, p1: float, t1_k: float) -> float:
        """Fresh-air flow (kg/s) delivered at intake pressure p2: the compressor map along its speed line, plus
        the flow through the wheel and ducts when the manifold is below the inlet pressure."""
        s = self.spec
        n = self.turbo_rpm / s.turbo_ref_rpm
        pr = p2 / p1
        m_max = s.comp_flow_ref_kgps * n
        pr_max = 1.0 + s.comp_pr_ref * n * n
        if pr <= 1.0:
            m_map = m_max
        else:
            m_map = m_max * math.sqrt(clamp(1.0 - (pr - 1.0) / max(pr_max - 1.0, 1e-6), 0.0, 1.0))
        duct = s.intake_duct_cda_m2 / math.sqrt(self.filter_restriction) * p1 / math.sqrt(R_AIR * t1_k) * psi(min(pr, 1.0))
        m = m_map + duct
        # intake throttle in series: the smaller of the two restrictions sets the flow
        a_thr = 2.2e-3 * (1.0 - math.cos(clamp(self.throttle, 0.0, 1.0) * math.pi / 2.0)) + 3.0e-5
        p_up = p1 * max(1.0, pr_max)
        m_thr = a_thr * p_up / math.sqrt(R_AIR * self.t_ic_k) * psi(min(p2 / p_up, 1.0))
        return min(m, m_thr)

    def step(self, dt: float, rpm: float, act: Actuators, key_on: bool, baro_pa: float, ambient_k: float,
             coolant_c: float, fuel_kgps: float, q_exh_w: float, dp_after_pa: float, lam_exh: float,
             kmh: float) -> None:
        s = self.spec
        # actuators: VGT, EGR valve, intake throttle (spring positions when off)
        vgt_cmd = act.vgt_cmd if key_on else 0.0
        tau_vgt = s.vgt_tau_s * (1.0 + 8.0 * self.vgt_sticky)
        if self.vgt_stuck is not None:
            self.vgt = self.vgt_stuck
        elif self.vgt_sticky > 0.0 and abs(vgt_cmd - self.vgt) < 0.12 * self.vgt_sticky:
            pass  # sooted vanes: small corrections do not move them
        else:
            self.vgt += (clamp(vgt_cmd, 0.0, 1.0) - self.vgt) * lowpass_alpha(dt, tau_vgt)
        egr_cmd = act.egr_cmd if key_on else 0.0
        if self.egr_stuck is not None:
            self.egr = self.egr_stuck
        else:
            self.egr += (clamp(egr_cmd, 0.0, 1.0) - self.egr) * lowpass_alpha(dt, s.egr_tau_s)
        thr_cmd = act.intake_throttle if key_on else 1.0
        self.throttle += (clamp(thr_cmd, 0.0, 1.0) - self.throttle) * lowpass_alpha(dt, s.intake_throttle_tau_s)

        p1 = baro_pa
        t1 = ambient_k
        # charge temperatures: compressor outlet, after the intercooler, EGR after its cooler, the mix
        pr = max(self.p2 / p1, 1.0)
        self.t_comp_k = t1 * (1.0 + (pr ** 0.2857 - 1.0) / s.comp_eff)
        ic_eff = s.intercooler_eff * clamp(0.6 + kmh / 100.0, 0.6, 1.0)
        self.t_ic_k = self.t_comp_k - ic_eff * (self.t_comp_k - t1)
        egr_eff = s.egr_cooler_eff if coolant_c > 40.0 else 0.45  # cooler (partly) bypassed when cold
        self.t_egr_k = self.t3_k - egr_eff * (self.t3_k - (coolant_c + 273.15))
        m_mix = self.air_flow + self.egr_flow
        t_mix = (self.air_flow * self.t_ic_k + self.egr_flow * self.t_egr_k) / m_mix if m_mix > 1e-5 else self.t_ic_k
        self.t2_k += (t_mix - self.t2_k) * lowpass_alpha(dt, 0.5)
        t2 = self.t2_k

        # intake manifold pressure (implicit): compressor + EGR in, cylinders and a boost leak out
        k_cyl = s.ve * s.displacement_m3 * (rpm / 120.0) / (R_AIR * t2)
        k_man = R_AIR * t2 / s.intake_volume_m3
        a_egr = s.egr_cda_max_m2 * self.egr
        p3 = self.p3
        sq_egr = math.sqrt(R_AIR * self.t_egr_k)
        sq2 = math.sqrt(R_AIR * t2)
        p_old = self.p2

        def egr_flow(p2: float) -> float:
            return a_egr * p3 / sq_egr * psi(p2 / p3) if p3 > p2 else 0.0

        def leak(p2: float) -> float:
            return self.boost_leak_cda_m2 * p2 / sq2 * psi(p1 / p2) if p2 > p1 else 0.0

        def f(p2: float) -> float:
            inflow = self._compressor(p2, p1, t1) + egr_flow(p2)
            return p2 - p_old - dt * k_man * (inflow - k_cyl * p2 - leak(p2))

        lo, hi = 0.25 * p1, 4.0 * p1
        p2 = _illinois(f, lo, hi, f(lo), f(hi), tol=1.0)
        self.p2 = p2
        self.air_flow = self._compressor(p2, p1, t1)
        self.egr_flow = egr_flow(p2)
        self.leak_flow = leak(p2)
        self.cyl_flow = k_cyl * p2
        m_charge = self.air_flow + self.egr_flow
        egr_share = self.egr_flow / m_charge if m_charge > 1e-5 else 0.0
        self.inert_frac = clamp(egr_share * min(1.0, 1.0 / max(lam_exh, 1.0)), 0.0, 0.9)

        # exhaust manifold temperature from the combustion energy
        m_exh = self.cyl_flow + fuel_kgps
        if m_exh > 1e-4 and q_exh_w > 0.0:
            t3_target = min(t2 + q_exh_w / (m_exh * CP_EXH), 1250.0)
        else:
            t3_target = t2
        self.t3_k += (t3_target - self.t3_k) * lowpass_alpha(dt, 0.4)
        # exhaust manifold pressure (quasi-steady: its volume fills in milliseconds)
        self.p4 = baro_pa + dp_after_pa
        a_t = s.turbine_area_open_m2 * (1.0 - (1.0 - s.turbine_area_closed_frac) * self.vgt)
        sq3 = math.sqrt(R_AIR * self.t3_k)
        p4 = self.p4

        def g(p: float) -> float:
            m_t = a_t * p / sq3 * psi(p4 / p) if p > p4 else 0.0
            m_e = a_egr * p / sq_egr * psi(p2 / p) if p > p2 else 0.0
            return m_t + m_e - m_exh

        lo, hi = p4 + 1.0, 8.0 * p4
        if m_exh < 1e-6 or g(lo) >= 0.0:
            self.p3 = lo
        else:
            self.p3 = _illinois(g, lo, hi, g(lo), g(hi), tol=1e-5)
        self.turb_flow = a_t * self.p3 / sq3 * psi(p4 / self.p3) if self.p3 > p4 else 0.0

        # turbocharger shaft
        er = _exp_ratio(p4 / self.p3) if self.p3 > p4 else 0.0
        self.p_turb = s.turbine_eff * self.turb_flow * CP_EXH * self.t3_k * er
        self.t4_k = self.t3_k * (1.0 - s.turbine_eff * er)
        pr2 = max(p2 / p1, 1.0)
        self.p_comp = self.air_flow * CP_AIR * t1 * (pr2 ** 0.2857 - 1.0) / s.comp_eff
        w = self.turbo_omega
        p_bear = s.turbo_bearing_k * w * w + (2.0 * w / 1000.0 if w > 0.0 else 0.0)
        w2 = w * w + 2.0 * (self.p_turb - self.p_comp - p_bear) * dt / s.turbo_inertia
        w_max = s.turbo_max_rpm * 1.1 / RPM_PER_RADS
        self.turbo_omega = clamp(math.sqrt(max(w2, 0.0)), 0.0, w_max)


# ====================================================================== aftertreatment
class Aftertreatment:
    """Oxidation catalyst (DOC) and particulate filter (DPF) in one can after the turbine. Carries the
    attribute names the shared code reads from the petrol ``Exhaust`` (cat_c, egt_c, lambda_b1s1, p_exh_pa)."""

    def __init__(self, spec: DieselSpec, ambient_c: float):
        self.spec = spec
        self.soak(ambient_c)
        self.soot_g = 4.0  # a normally used filter
        self.ash_g = 2.0
        self.dp_kpa = 0.0
        self.flow_m3s = 0.0
        self.lambda_b1s1 = 9.99
        self.lambda_port = 9.99
        self.lambda_post = 9.99
        self.p_exh_pa = 101325.0
        self.exotherm_w = 0.0
        self.soot_burn_gps = 0.0
        self.regen_burn = False
        self.osc_state = 0.0
        self.pre_sensor_leak = 0.0
        self.cat_health = 1.0
        # Fault hooks
        self.doc_health = 1.0  # oxidation catalyst activity
        self.dpf_cracked = False

    def soak(self, temp_c: float) -> None:
        self.egt_c = self.t4_c = self.cat_c = self.dpf_c = self.cat_in_c = self.wall_c = temp_c

    def dp_pa(self, m_kgps: float, baro_pa: float) -> float:
        """Pressure drop of the DPF and silencer at this exhaust flow."""
        s = self.spec
        t = self.dpf_c + 273.15
        q = m_kgps * R_AIR * t / baro_pa
        k = s.dpf_k_clean + s.dpf_k_soot * self.soot_g + s.dpf_k_ash * self.ash_g
        if self.dpf_cracked:
            k *= 0.15
        return q * k * 1000.0 + s.silencer_k * m_kgps * m_kgps

    def step(self, dt: float, m_exh: float, t3_k: float, t4_k: float, hc_kgps: float, soot_in_gps: float,
             lam: float, ambient_c: float, kmh: float, baro_pa: float, p3: float) -> None:
        s = self.spec
        self.egt_c = t3_k - 273.15
        self.t4_c = t4_k - 273.15
        self.cat_in_c = self.t4_c
        self.p_exh_pa = p3
        self.lambda_b1s1 = self.lambda_port = self.lambda_post = lam
        loss = 1.5 + 0.05 * kmh  # W/K from the can to the air under the car
        # DOC: hydrocarbons from post-injection burn on it once it is lit off
        light = clamp((self.cat_c - 170.0) / 80.0, 0.0, 1.0) * self.doc_health
        o2 = clamp((lam - 1.0) / 0.1, 0.0, 1.0)
        self.exotherm_w = hc_kgps * s.lhv_j_per_kg * light * o2
        q_in = m_exh * CP_EXH * (self.t4_c - self.cat_c)
        self.cat_c += dt * (q_in + self.exotherm_w - loss * (self.cat_c - ambient_c)) / s.doc_heat_capacity_j_k
        # DPF: soot loading and burning (NO2 from about 250 °C, oxygen from about 550 °C)
        t = self.dpf_c
        passive = self.soot_g * clamp((t - 250.0) / 200.0, 0.0, 1.0) / 40000.0
        active = self.soot_g / 450.0 * 2.0 ** ((t - 600.0) / 25.0) * o2 if t > 520.0 else 0.0
        burn = min(passive + active, self.soot_g / max(dt, 1e-3))
        self.regen_burn = active > passive
        self.soot_burn_gps = burn
        filt = 0.25 if self.dpf_cracked else 0.985
        self.soot_g = max(0.0, self.soot_g + dt * (soot_in_gps * filt - burn))
        self.ash_g += dt * soot_in_gps * 0.002
        q_dpf = m_exh * CP_EXH * (self.cat_c - t) + burn * SOOT_HEAT_J_PER_G
        self.dpf_c += dt * (q_dpf - loss * 1.5 * (t - ambient_c)) / s.dpf_heat_capacity_j_k
        self.wall_c = self.dpf_c
        self.flow_m3s = m_exh * R_AIR * (self.dpf_c + 273.15) / baro_pa
        self.dp_kpa = (self.dp_pa(m_exh, baro_pa) - s.silencer_k * m_exh * m_exh) / 1000.0


# ====================================================================== glow plugs
class GlowPlugs:
    def __init__(self, spec: DieselSpec, ambient_c: float):
        self.spec = spec
        self.tip_c = [ambient_c] * 4
        self.current_a = 0.0
        # Fault hooks
        self.failed = [False] * 4
        self.module_failed = False

    def step(self, dt: float, on: bool, vbatt: float, coolant_c: float, running: bool, load: float) -> None:
        s = self.spec
        powered = on and not self.module_failed
        cur = 0.0
        for i in range(4):
            if powered and not self.failed[i]:
                target = s.glow_tip_max_c * clamp(vbatt / 12.5, 0.6, 1.1)
                tau = s.glow_tau_s
                cur += 14.0 if self.tip_c[i] < 600.0 else 9.0
            else:
                target = coolant_c + (350.0 + 300.0 * load if running else 0.0)
                tau = 6.0
            self.tip_c[i] += (target - self.tip_c[i]) * lowpass_alpha(dt, tau)
        self.current_a = cur


# ====================================================================== the plant
class DieselPlant:
    """The diesel car: engine, air path, rail, aftertreatment, glow plugs, plus the shared thermal, electrical
    and vehicle models. Same outward shape as the petrol ``Plant`` where shared code reads it."""

    family = "diesel"

    def __init__(self, env: Environment, rng: random.Random, dt: float, spec: DieselSpec | None = None):
        self.spec = spec or DIESEL_SPEC
        self.env = env
        self.rng = rng
        amb_k = env.ambient_c + 273.15
        self.air = DieselAir(self.spec, env.baro_kpa * 1000.0, amb_k)
        self.rail = CommonRail(self.spec)
        self.engine = DieselEngineCore(self.spec, rng)
        self.exhaust = Aftertreatment(self.spec, env.ambient_c)
        self.thermal = Thermal(self.spec, env.ambient_c)
        self.elec = Electrical(self.spec)
        self.glow = GlowPlugs(self.spec, env.ambient_c)
        self.vehicle = Vehicle()
        self.vehicle_kmh = 0.0
        self.tank_l = 50.0
        self.fuel_l = 30.0
        self.starter_interlock = True
        self.starter_engaged = False
        self.cam_deg = 0.0
        self.cam_sensor_offset_deg = 0.0
        self.mbt = 0.0
        self.injected_mg = [0.0] * 4  # what the injectors actually delivered (main + pilot), mg/stroke
        self.post_mg = 0.0
        self.fuel_kgps = 0.0
        self.q_exh_w = 0.0
        # Fault hooks
        self.injector_flow = [1.0, 1.0, 1.0, 1.0]  # delivered / commanded
        self.fuel_pressure_factor = 1.0  # petrol hook (unused)
        self.evap = None

    # ----------------------------------------------------------------- setup helpers
    def soak(self, temp_c: float) -> None:
        self.thermal.soak(temp_c)
        self.exhaust.soak(temp_c)
        self.glow.tip_c = [temp_c] * 4
        k = temp_c + 273.15
        a = self.air
        a.t2_k = a.t3_k = a.t4_k = a.t_ic_k = a.t_egr_k = a.t_comp_k = k
        if self.vehicle.auto is not None:
            self.vehicle.auto.soak(temp_c)

    def set_warm(self, coolant_c: float = 90.0, oil_c: float = 95.0, cat_c: float = 250.0) -> None:
        t = self.thermal
        t.coolant_c, t.oil_c = coolant_c, oil_c
        t.underhood_c = self.env.ambient_c + 0.45 * (coolant_c - self.env.ambient_c)
        t.iat_c = self.env.ambient_c + 0.35 * (t.underhood_c - self.env.ambient_c)
        ex = self.exhaust
        ex.cat_c = ex.dpf_c = cat_c
        ex.egt_c = ex.t4_c = ex.cat_in_c = 0.8 * cat_c
        self.engine.wall_warm = clamp((coolant_c - 20.0) / 70.0, 0.0, 1.0)
        if self.vehicle.auto is not None:
            self.vehicle.auto.soak(coolant_c - 5.0)

    # ----------------------------------------------------------------- simulation
    def step(self, dt: float, act: Actuators, drv: DriverInputs) -> None:
        s = self.spec
        env = self.env
        baro_pa = env.baro_kpa * 1000.0
        th = self.thermal
        eng = self.engine
        rpm = eng.rpm
        key_on = drv.ecu_powered
        cycles = rpm / 120.0

        # injection: the ECU timed each injector for the rail pressure it measured; the delivery follows the
        # true pressure (√p) and the injector's own flow
        p_true = self.rail.bar
        p_ref = max(act.inj_rail_ref_bar, 50.0)
        can_inject = key_on and p_true > 120.0 and rpm > 50.0
        f_p = math.sqrt(p_true / p_ref) if can_inject else 0.0
        self.injected_mg = [((act.inj_main_mg[i] + act.inj_pilot_mg) * f_p * self.injector_flow[i]) if can_inject
                            else 0.0 for i in range(4)]
        self.post_mg = act.inj_post_mg * f_p if can_inject else 0.0
        fuel_cyl_kgps = sum(self.injected_mg) * 1.0e-6 * cycles  # mg/stroke · strokes/s per cylinder · 4 / 4
        post_kgps = self.post_mg * 4.0 * 1.0e-6 * cycles
        self.fuel_kgps = fuel_cyl_kgps + post_kgps
        inj_m3s = self.fuel_kgps / s.fuel_density
        self.rail.step(dt, rpm, act.rail_metering, act.rail_pcv, inj_m3s, key_on)

        self.glow.step(dt, act.glow and key_on, self.elec.bus_v, th.coolant_c, rpm > 400.0, eng.load_rel)

        lam_prev = sum(eng.lambda_comb) / 4.0
        dp_after = self.exhaust.dp_pa(self.air.turb_flow, baro_pa)
        self.air.step(dt, rpm, act, key_on, baro_pa, th.iat_c + 273.15, th.coolant_c, self.fuel_kgps,
                      self.q_exh_w, dp_after, lam_prev, abs(self.vehicle_kmh))

        veh = self.vehicle
        veh.coolant_c, veh.ambient_c = th.coolant_c, env.ambient_c
        if veh.auto is not None:
            starter_on = drv.starter and (not self.starter_interlock or drv.selector in ("P", "N"))
        else:
            if drv.gear != veh.gear and not veh.shift(drv.gear, drv.clutch):
                drv.gear = veh.gear
            starter_on = drv.starter and (
                not self.starter_interlock or veh.gear == 0 or drv.clutch >= veh.spec.shift_clutch_min
            )
        self.starter_engaged = starter_on
        accessory = self.elec.alt_torque_nm + 1.0 + (6.0 if drv.ac and rpm > 500 else 0.0) + self.rail.pump_torque
        eng.step(dt, self.air.cyl_flow, self.air.inert_frac, self.injected_mg, act.inj_soi_deg, self.air.t2_k,
                 self.glow.tip_c, th.coolant_c, th.oil_c, self.air.p2, self.air.p3, starter_on, self.elec.bus_v,
                 accessory, key_on)
        veh.step(dt, eng, drv.clutch, drv.brake, drv.handbrake)
        self.vehicle_kmh = veh.kmh
        self.fuel_l = max(0.0, self.fuel_l - self.fuel_kgps / 0.83 * dt)
        if self.fuel_l <= 0.05:
            self.rail.pump_health = 0.0

        # exhaust energy and the aftertreatment
        self.q_exh_w = eng.fuel_burned * s.lhv_j_per_kg * eng.exh_frac
        m_exh = self.air.cyl_flow + self.fuel_kgps
        o2_air = self.air.cyl_flow * (1.0 - self.air.inert_frac)
        fuel_all = self.fuel_kgps
        lam = min(9.99, o2_air / (fuel_all * s.afr_stoich)) if fuel_all > 1e-7 else 9.99
        hc = post_kgps + eng.fuel_unburned
        self.exhaust.step(dt, m_exh, self.air.t3_k, self.air.t4_k, hc, eng.soot_gps, lam, env.ambient_c,
                          abs(self.vehicle_kmh), baro_pa, self.air.p3)

        running = eng.rpm > 300.0
        th.step(dt, running, eng.fuel_burned * s.lhv_j_per_kg, eng.friction_power, env.ambient_c,
                abs(self.vehicle_kmh), act.fan if key_on else 0, self.air.air_flow * 1000.0)
        noload = s.starter_noload_rpm
        starter_frac = clamp(1.0 - eng.rpm / noload, 0.0, 1.0)
        self.elec.step(dt, key_on, starter_on, eng.rpm, eng.omega, starter_frac, act.fan if key_on else 0,
                       act.wb_heater and key_on, False, drv.lights, extra_load_a=self.glow.current_a)
