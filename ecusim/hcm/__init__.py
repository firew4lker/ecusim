# SPDX-License-Identifier: GPL-3.0-or-later
"""Hybrid control module (HCM) of the power-split hybrid (DESIGN §18.4): the master of the powertrain.

It turns the accelerator and brake pedal into a wheel torque, decides whether the engine runs and at what speed
and torque (on its efficiency line), holds that speed with MG1, makes up the wheel torque with MG2 within the
battery's power limits, blends regenerative and friction braking, and runs the READY sequence with the BMS.
It talks to the ECM over the powertrain bus: engine request and torque demand out, engine speed and state in.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field

from ..calib.hybrid import HybridSpec
from ..core.signals import KEY_START, DriverInputs, HybridCommand, HybridReadings
from ..core.tables import Table1D, clamp
from ..ecu.diag.dtc import DtcManager
from ..plant.engine import RPM_PER_RADS
from ..tcm import _Debounce

WHEEL_RADIUS_M = 0.305


@dataclass
class HcmCal:
    system_kw: float = 100.0  # most the powertrain delivers at the wheels
    wheel_torque_nm: float = 2600.0  # at low speed (MG2 and the engine together)
    mass_kg: float = 1420.0  # for the brake blending (the brake demand is a deceleration)
    ev_max_kmh: float = 70.0  # above this the engine runs (MG1's speed limit and efficiency)
    p_on_kw: float = 14.0  # engine starts above this power demand ...
    p_off_kw: float = 9.0  # ... and stops below this
    soc_target: float = 0.55  # charge-sustaining
    soc_low: float = 0.42  # below: engine on to charge
    soc_k_kw: float = 80.0  # charge power per unit of state-of-charge error
    creep_nm: float = 320.0  # wheel torque at standstill in D with the brake released
    coast_d_nm: float = 220.0  # regeneration when lifting off in D (feels like engine braking)
    coast_b_nm: float = 650.0  # ... in B
    regen_min_kmh: float = 6.0  # below this the friction brakes stop the car
    min_on_s: float = 4.0
    warmup_s: float = 30.0  # first start with a cold engine: run for the catalyst
    line_rpm: tuple[float, float, float] = (1000.0, 32.0, 5200.0)  # engine speed = a + b·kW, up to c
    engine_tmax: Table1D = field(default_factory=lambda: Table1D([800, 1500, 2500, 3500, 4500, 5500],
                                                                 [130, 150, 165, 172, 170, 150]))
    mg1_kp: float = 0.025  # MG1 torque per rpm of engine speed error
    mg1_ki: float = 0.06
    # plug-in: charge-depleting until the battery is down to cd_floor, then charge-sustaining around it
    cd_floor: float = 0.18
    cd_p_on_kw: float = 70.0
    maintenance_km: float = 500.0  # electric-only distance after which the engine runs once
    maintenance_s: float = 600.0


HYBRID_HCM = HcmCal()
PLUGIN_HCM = HcmCal(system_kw=120.0, wheel_torque_nm=3000.0, mass_kg=1600.0, ev_max_kmh=135.0, soc_target=0.18,
                    soc_low=0.14, soc_k_kw=200.0)


class HCM:
    def __init__(self, spec: HybridSpec, cal: HcmCal | None = None) -> None:
        self.spec = spec
        self.ev_km_since_engine = 0.0  # kept across drives (keep-alive memory)
        self.cal = cal or (PLUGIN_HCM if spec.plug_in else HYBRID_HCM)
        self.cmd = HybridCommand()
        self.dtc = DtcManager(capture=self._capture)
        self.powered = False
        self._reset()

    def _reset(self) -> None:
        self.want_ready = False
        self.ready = False
        self.engine_on = False
        self.t_on = 0.0
        self.t_off = 10.0
        self.warm_done = False
        self.n_target = 0.0
        self.t_e_req = 0.0
        self.i_mg1 = 0.0
        self.wheel_nm = 0.0
        self.regen_nm = 0.0
        self.p_wheel = 0.0
        self.p_need = 0.0
        self.mode = "off"  # off, ready, ev, hybrid, charge, regen
        self.charge_depleting = False
        self.ev_button = False
        self.v_kmh = 0.0
        self.engine_rpm = 0.0
        self.refused = ""  # why READY or EV mode was refused (for the cluster)
        self._readings = HybridReadings()
        self.start_t = 0.0  # MG1 spinning the engine without it running
        self.engine_failed = False  # P0A0F: the engine will not start; EV and limp only
        self.mg1_failed = False  # no generator: the engine cannot be held, EV only
        self.mg2_failed = False  # no traction motor: the car cannot move
        self.dcdc_t = 0.0
        self.maintenance = False
        self.te_ramp = 0.0
        self.p_excess = 0.0
        self._checks = {
            "mg2_pos": _Debounce("P0A3F", 0.2, 5.0),
            "mg1_pos": _Debounce("P0A4B", 0.2, 5.0),
            "inv_hot": _Debounce("P0A78", 5.0, 30.0),
            "inv_cool": _Debounce("P0A93", 5.0, 60.0),
            "dcdc": _Debounce("P0A94", 10.0, 30.0),
        }

    def _capture(self) -> dict:
        return {"vss": self.v_kmh, "rpm": self.engine_rpm}

    def power_down(self) -> None:
        if self.powered:
            self.dtc.end_trip()
        self.powered = False
        ev = self.ev_button
        self._reset()
        self.ev_button = ev
        self.cmd.mg1_nm = self.cmd.mg2_nm = 0.0
        self.cmd.park = True
        self.cmd.friction_share = 1.0
        self.cmd.dcdc = False

    # ------------------------------------------------------------------ helpers
    def _speed_kmh(self, r: HybridReadings) -> float:
        s = self.spec
        w_ring = r.mg2_rpm / RPM_PER_RADS / s.mg2_reduction
        return w_ring / s.ring_to_wheel * WHEEL_RADIUS_M * 3.6

    # ------------------------------------------------------------------ main step
    def step(self, dt: float, r: HybridReadings, drv: DriverInputs, key: str, ecm, bms, engine_rpm: float,
             vss_kmh: float) -> HybridCommand:
        c, s = self.cal, self.spec
        cmd = self.cmd
        if key not in ("on", KEY_START):
            self.power_down()
            ecm.engine_request = False
            ecm.engine_demand_pct = 0.0
            # plug-in charging with the car off: the BMS runs it, the contactors and the DC-DC follow it
            cmd.contactors = bms.contactors
            cmd.charge_w = bms.charge_w
            cmd.batt_fan = bms.fan
            cmd.dcdc = bms.charging
            return cmd
        cmd.charge_w = 0.0
        self.powered = True
        self._readings = r
        self.engine_rpm = engine_rpm
        rep = self.dtc.report
        k = self._checks
        live = bms.ready
        if k["mg2_pos"].update(dt, not r.mg2_ok, rep, testable=live):
            self.mg2_failed = True
        if k["mg1_pos"].update(dt, not r.mg1_ok, rep, testable=live):
            self.mg1_failed = True
        k["inv_hot"].update(dt, r.inverter_temp_c > 100.0, rep, testable=live)
        # the inverter's coolant pump reports its speed; no signal (or a hot inverter) means no flow
        k["inv_cool"].update(dt, not r.inv_pump_ok or r.inverter_temp_c > 75.0, rep, testable=live)
        # DC-DC: the 12 V system must sit at charging voltage once READY
        k["dcdc"].update(dt, r.aux_v < 12.8, rep, testable=live and self.cmd.dcdc)

        # ---- READY: start button (key to START) with the brake pressed; the BMS closes the contactors
        plugged = s.plug_in and r.plug_state != "none"
        if key == KEY_START and not self.want_ready:
            if plugged:
                self.refused = "plugged"  # drive-away interlock: unplug first
            elif drv.brake > 0.1:
                self.want_ready = True
                self.refused = ""
            else:
                self.refused = "brake"
        self.ready = bms.ready
        if self.want_ready and not bms.ready and bms.fault_shutdown:
            self.refused = "hybrid"
        cmd.dcdc = self.ready
        cmd.contactors = bms.contactors
        cmd.batt_fan = bms.fan
        sel = drv.selector
        cmd.park = sel == "P" or not self.ready
        v = self._speed_kmh(r) if r.mg2_ok else vss_kmh
        self.v_kmh = v
        w_wheel = v / 3.6 / WHEEL_RADIUS_M
        moving_sel = sel in ("D", "B", "R") and self.ready

        # ---- wheel torque the driver asks for
        pedal = clamp(ecm.driver_pedal_pct / 100.0, 0.0, 1.0)
        t_max = min(c.wheel_torque_nm, c.system_kw * 1000.0 / max(abs(w_wheel), 1.0))
        t_w = 0.0
        if moving_sel:
            sign = -1.0 if sel == "R" else 1.0
            t_w = sign * pedal ** 1.3 * t_max
            if pedal < 0.02 and v < 10.0:
                t_w += sign * c.creep_nm * (1.0 - v / 10.0) * (1.0 - clamp(drv.brake * 4.0, 0.0, 1.0))
            if pedal < 0.02 and v > 15.0 and sel != "R":
                t_w -= c.coast_b_nm if sel == "B" else c.coast_d_nm
        # brakes: as much as the battery and MG2 can take is regeneration, the rest friction
        f_brake = drv.brake * c.mass_kg * 9.0
        regen_force = 0.0
        if moving_sel and v > c.regen_min_kmh and f_brake > 0.0 and sel != "R":
            w2 = abs(r.mg2_rpm) / RPM_PER_RADS
            mg2_force = s.mg2_torque_nm * s.mg2_reduction * s.ring_to_wheel / WHEEL_RADIUS_M
            if w2 > 1.0:
                mg2_force = min(mg2_force, s.mg2_power_kw * 1000.0 / w2 * s.mg2_reduction * s.ring_to_wheel
                                / WHEEL_RADIUS_M)
            batt_force = bms.p_chg_max / max(v / 3.6, 0.5)
            regen_force = clamp(min(f_brake, mg2_force, batt_force) - max(-t_w, 0.0) / WHEEL_RADIUS_M, 0.0, f_brake)
            t_w -= regen_force * WHEEL_RADIUS_M
        cmd.friction_share = 1.0 - regen_force / f_brake if f_brake > 0.0 else 1.0
        self.wheel_nm = t_w
        self.regen_nm = -t_w if t_w < 0.0 else 0.0

        # ---- power management
        self.p_wheel = p_w = t_w * w_wheel
        soc = bms.soc
        self.charge_depleting = s.plug_in and soc > c.cd_floor
        if self.charge_depleting:
            p_chg, p_on, p_off = 0.0, c.cd_p_on_kw * 1000.0, (c.cd_p_on_kw - 15.0) * 1000.0
        else:
            p_chg = clamp(c.soc_k_kw * 1000.0 * (c.soc_target - soc), -8000.0, 15000.0)
            p_on, p_off = c.p_on_kw * 1000.0, c.p_off_kw * 1000.0
        p_aux = 600.0
        self.p_need = p_need = max(p_w, 0.0) + p_chg + p_aux
        cold = r.inverter_temp_c < 999.0 and ecm.ect_start < 40.0 and not self.warm_done
        warming = self.engine_on and cold and self.t_on < c.warmup_s
        battery_short = p_w > 0.0 and p_w + p_aux > bms.p_dis_max * 0.9
        ev_limit = c.ev_max_kmh if not self.ev_button else min(c.ev_max_kmh, 50.0)
        want_on = self.ready and (p_need > p_on or v > ev_limit or soc < c.soc_low or battery_short
                                  or ecm.inspection or pedal > 0.9)
        if s.plug_in and self.ev_km_since_engine > c.maintenance_km and self.ready and v > 5.0:
            self.maintenance = True
        if self.maintenance:
            want_on = True  # maintenance run: oil and fuel circulate, the catalyst and sensors are kept alive
            if self.engine_on and self.t_on > c.maintenance_s:
                self.maintenance = False
                self.ev_km_since_engine = 0.0
        if self.engine_failed or self.mg1_failed:
            want_on = False  # limp: electric only, as far as the battery goes
        if self.ev_button and want_on and not (v > ev_limit or soc < c.soc_low or battery_short or pedal > 0.9):
            want_on = False  # EV mode: stay electric while the battery and the speed allow it
        want_off = (not self.ready) or (p_need < p_off and v < ev_limit - 5.0 and soc > c.soc_low + 0.03
                                        and not battery_short and not ecm.inspection and not warming
                                        and self.t_on > c.min_on_s and pedal < 0.9)
        if not self.engine_on and want_on:
            self.engine_on = True
            self.t_on = 0.0
        elif self.engine_on and want_off:
            self.engine_on = False
            self.t_off = 0.0
            if self.t_on > c.warmup_s:
                self.warm_done = True
        if self.engine_on:
            self.t_on += dt
        else:
            self.t_off += dt
            self.ev_km_since_engine += v * dt / 3600.0
        running = ecm.mode == "run"
        # P0A0F: MG1 has spun the engine for 3 s and it has not started (no fuel, no spark, no compression), or
        # it is "running" only because MG1 keeps driving it (fuelled, but making no torque of its own)
        dead = running and self.t_on > 2.0 and self.t_e_req > 15.0 and self.cmd.mg1_nm > 5.0
        if self.engine_on and ((not running and engine_rpm > 600.0) or dead):
            self.start_t += dt
            if self.start_t > 3.0:
                rep("P0A0F", True)
                self.engine_failed = True
                self.engine_on = False
        else:
            self.start_t = 0.0

        # ---- engine operating point (efficiency line) and the ECM's requests
        if self.engine_on:
            if not running:
                n_t, t_e = 1000.0, 0.0  # MG1 spins the engine up; the ECM fuels it once synchronised
            elif warming:
                n_t, t_e = 1150.0, 8.0  # catalyst warm-up: low load, the ECM retards the spark
            else:
                p_e = max(p_need, 4000.0)
                a, b, top = c.line_rpm
                n_t = clamp(a + b * p_e / 1000.0, a, top)
                t_e = min(p_e / (n_t / RPM_PER_RADS), c.engine_tmax(n_t))
            # MG1 must stay inside its speed range: that bounds the engine speed at this road speed
            S_, R_ = float(s.sun_teeth), float(s.ring_teeth)
            ring_rpm = r.mg2_rpm / s.mg2_reduction
            k_ = (S_ + R_) / S_
            # ... and within its power: reacting the engine's torque at a high MG1 speed needs more than it has
            t_react = max(t_e, 30.0) / k_
            mg1_cap = min(0.92 * s.mg1_max_rpm, s.mg1_power_kw * 1000.0 / t_react * RPM_PER_RADS)
            n_hi = (mg1_cap + R_ / S_ * ring_rpm) / k_
            n_lo = max(0.0, (-0.92 * s.mg1_max_rpm + R_ / S_ * ring_rpm) / k_)
            n_t = clamp(n_t, n_lo, n_hi)
            # bring the engine's torque in gradually after a start (MG1 has to take it over smoothly)
            self.te_ramp = min(self.te_ramp + 150.0 * dt, 200.0) if running else 0.0
            t_e = min(t_e, self.te_ramp)
            # engine running ahead of its target (MG1 at its power limit cannot hold it): ask it for less
            t_e *= clamp(1.0 - (engine_rpm - n_t - 150.0) / 800.0, 0.0, 1.0)
            self.n_target, self.t_e_req = n_t, t_e
            ecm.engine_request = True
            ecm.engine_demand_pct = clamp(t_e / c.engine_tmax(max(engine_rpm, 800.0)) * 100.0, 0.0, 100.0)
        else:
            self.n_target, self.t_e_req = 0.0, 0.0
            ecm.engine_request = False
            ecm.engine_demand_pct = 0.0

        # ---- MG1: holds the engine speed (spins it up to start, brings it to rest when it stops)
        S, R = float(s.sun_teeth), float(s.ring_teeth)
        k = (S + R) / S
        t1 = 0.0
        if self.ready and (self.engine_on or engine_rpm > 150.0):
            t_e_est = self.t_e_req if running and self.engine_on else -15.0  # unfuelled: friction and pumping
            err = self.n_target - engine_rpm
            self.i_mg1 = clamp(self.i_mg1 + c.mg1_ki * err * dt, -30.0, 30.0)
            t1 = -t_e_est / k + c.mg1_kp * err + self.i_mg1
            w1_now = abs(r.mg1_rpm) / RPM_PER_RADS
            t1_max = s.mg1_torque_nm if w1_now < 1.0 else min(s.mg1_torque_nm, s.mg1_power_kw * 1000.0 / w1_now)
            t1 = clamp(t1, -t1_max, t1_max)  # what MG1 can really give at this speed
        else:
            self.i_mg1 = 0.0
        # ---- plug-in, electric driving: the one-way clutch holds the engine, so MG1 can drive the wheels too
        # (spinning backwards); it takes what MG2 cannot deliver
        if s.one_way_clutch and self.ready and not self.engine_on and engine_rpm < 50.0 and t_w > 0.0 \
                and not self.mg1_failed:
            w2 = abs(r.mg2_rpm) / RPM_PER_RADS
            mg2_max = s.mg2_torque_nm if w2 < 1.0 else min(s.mg2_torque_nm, s.mg2_power_kw * 1000.0 / w2)
            extra = t_w / s.ring_to_wheel - mg2_max * s.mg2_reduction
            if extra > 0.0:
                t1 = -clamp(extra * S / R, 0.0, s.mg1_torque_nm)
        # ---- MG2: what the wheels need beyond the planetary's share
        t_ring_pg = -t1 * R / S
        t2 = (t_w / s.ring_to_wheel - t_ring_pg) / s.mg2_reduction if self.ready else 0.0
        t2 = clamp(t2, -s.mg2_torque_nm, s.mg2_torque_nm) if not self.mg2_failed else 0.0
        # ---- keep the battery inside its limits
        w1 = r.mg1_rpm / RPM_PER_RADS
        w2 = r.mg2_rpm / RPM_PER_RADS
        eff = s.motor_eff

        def elec(t: float, w: float) -> float:
            p = t * w
            return p / eff if p > 0.0 else p * eff

        p1 = elec(t1, w1)
        p_b = p1 + elec(t2, w2) + p_aux
        # what the pack actually delivers trims the estimate (MG1 may generate less than commanded)
        p_meas = r.batt_v_cells * r.batt_a
        self.p_excess = clamp(self.p_excess + 2.0 * (p_meas - bms.p_dis_max) * dt, 0.0, 40000.0) \
            if self.ready else 0.0
        p_allow = bms.p_dis_max - self.p_excess
        if p_b > p_allow and t2 * w2 > 0.0 and abs(w2) > 1.0:
            t2 = max(0.0, p_allow - p1 - p_aux) * eff / abs(w2) * math.copysign(1.0, t2)
        elif p_b < -bms.p_chg_max and t2 * w2 < 0.0 and abs(w2) > 1.0:
            t2 = -max(0.0, bms.p_chg_max + p1 + p_aux) / eff / abs(w2) * math.copysign(1.0, w2)
        cmd.mg1_nm, cmd.mg2_nm = t1, t2

        if not self.ready:
            self.mode = "off"
        elif self.engine_on and not running:
            self.mode = "starting"
        elif self.engine_on:
            self.mode = "charge" if p_w <= 0.0 else "hybrid"
        elif self.regen_nm > 0.0 and v > 1.0:
            self.mode = "regen"
        else:
            self.mode = "ev" if v > 0.5 else "ready"
        return cmd

    @property
    def mil(self) -> bool:
        return self.dtc.mil_on

    def obd_values(self) -> dict:
        """What the HCM answers on the diagnostic bus (DESIGN §18.5)."""
        d = self.dtc
        return {
            "running": self.ready,
            "mon01": ((0x80 if self.mil else 0x00) | min(len(d.confirmed), 0x7F), 0x04, 0x00, 0x00),
            "obd_standard": 0x06,
            "vss": self.v_kmh,
            "rpm": self.engine_rpm,
            "dtc_confirmed": tuple(d.confirmed),
            "dtc_pending": tuple(d.pending),
            "dtc_permanent": tuple(d.permanent),
            "freeze_frame": (d.freeze_frame.code, d.freeze_frame.values) if d.freeze_frame else None,
            "mode06": {},
        }
