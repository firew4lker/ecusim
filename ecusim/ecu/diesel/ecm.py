# SPDX-License-Identifier: GPL-3.0-or-later
"""Diesel engine control module (DESIGN §17.5): modes, torque structure, idle governor, rail pressure, boost,
EGR and intake throttle, injection timing, glow plugs, cylinder balance, DPF soot model and regeneration.

Shares the petrol ECM's outward shape (mode, act, obd_values, diag, KAM) so the simulator, OBD server and UI
treat both alike."""

from __future__ import annotations

import math

from ...calib.diesel import fmep_diesel_bar
from ...core.signals import KEY_START, Actuators, Readings
from ...core.tables import clamp, lowpass_alpha
from ...plant.air import R_AIR
from ..cal import Calibration
from ..diag import Diagnostics
from . import cal as dcal
from .inputs import DieselInputs

MODE_OFF, MODE_KOEO, MODE_CRANK, MODE_RUN = "off", "koeo", "crank", "run"

# Generic OBD the diesel answers (DESIGN §17.6): no fuel trims, spark, narrow-band O2 or EVAP
DIESEL_PIDS = frozenset({
    0x01, 0x04, 0x05, 0x0B, 0x0C, 0x0D, 0x0F, 0x10, 0x11, 0x13, 0x1C, 0x1F, 0x21, 0x23, 0x2C, 0x2D, 0x2F, 0x30,
    0x31, 0x33, 0x34, 0x3C, 0x41, 0x42, 0x46, 0x49, 0x4A, 0x4D, 0x4E, 0x51, 0x5C, 0x5D, 0x5E, 0x61, 0x62, 0x63,
    0x65, 0x69, 0x6A, 0x6B, 0x6D, 0x70, 0x71, 0x75, 0x77, 0x78, 0x7A, 0x7C, 0x87, 0x8B, 0x8E, 0xA2,
})
DIESEL_FREEZE_PIDS = frozenset({0x02, 0x04, 0x05, 0x0B, 0x0C, 0x0D, 0x0F, 0x10, 0x1F, 0x23, 0x2F, 0x33, 0x42, 0x46,
                                0x5E, 0x70, 0x71, 0x7A, 0xA2})


class _FuelState:
    """What shared code (monitors, inputs, snapshot) reads from ``ecm.fuel`` on the petrol, for the diesel."""

    def __init__(self) -> None:
        self.reset()

    def reset(self) -> None:
        self.injected_gps = 0.0
        self.dfco = False
        self.rev_cut = False
        self.closed_loop = False
        self.pe = False
        self.stft = self.ltft_active = self.dtrim = self.stft_i = 0.0
        self.ltft = [0.0] * 4
        self.status = 0
        self.lambda_cmd = 0.0
        self.pw_ms = 0.0


class _IdleState:
    def __init__(self) -> None:
        self.reset()

    def reset(self) -> None:
        self.idle_active = False
        self.target_rpm = 0.0
        self.err = 0.0
        self.i_term = 0.0
        self.throttle = 1.0


class DieselECM:
    family = "diesel"

    def __init__(self, region: str = "eu", cal: Calibration | None = None) -> None:
        self.region = region
        self.cal = cal or dcal.calibration()
        self.inputs = DieselInputs(self.cal)
        self.fuel = _FuelState()
        self.air = _IdleState()
        self.act = Actuators()
        self.mode = MODE_OFF
        self.t = 0.0
        self.baro_kpa = 101.3
        self.baro_sensor_kpa = 101.3
        self.ambient_est_c = 15.0
        self.cat_est_c = 15.0
        self._last_r = Readings()
        self.tcm_torque_reduction = 0.0
        self.drive_engaged = False
        self.gearbox = "manual"
        self.evap_request = None
        self.purge_inhibit = False
        self.balance = [0.0] * 4
        self.soot_model_g = 4.0
        self.soot_est_g = 4.0
        self.service_regen = False
        self.regen_km: list[float] = []  # odometer (ECU distance) at the start of recent regenerations
        self.km = 0.0
        self.regen_count = 0
        self.diag = Diagnostics(self, family="diesel")
        self._power_down()

    # ------------------------------------------------------------------ helpers
    def _power_down(self) -> None:
        if hasattr(self, "diag"):
            self.diag.power_down()
        self.mode = MODE_OFF
        self.t_key = 0.0
        self.t_run = 0.0
        self.ect_start = 15.0
        self.iat_start = 15.0
        self.synced = False
        self._revs_start: float | None = None
        self.q = 0.0  # injected quantity commanded (mg/stroke, main + pilot)
        self.q_driver = 0.0
        self.q_demand = 0.0
        self.q_idle = 0.0
        self.q_smoke = 99.0
        self.q_max = 0.0
        self.load_rel = 0.0
        self.calc_load = 0.0
        self.pedal_pct = 0.0
        self.cat_heat = 0.0
        self.wb_ready = False
        self.nb_ready = False
        self.fan = 0
        self.rail_set = 0.0
        self.rail_i = 0.0
        self.boost_set = 101.0
        self.boost_closed_loop = False
        self.vgt_i = 0.0
        self.boost_rate = 0.0
        self._boost_prev: float | None = None
        self.maf_set = 0.0
        self.egr_rate = 0.0
        self.egr_i = 0.0
        self.thr_i = 0.0
        self.preglow_s = 0.0
        self.glow_lamp = False
        self.post_i = 0.0
        self.egr_intrusive_close = False  # set by the EGR monitor for its closed-valve check
        self.rail_decay_test = False  # set by the fuel-system monitor: metering valve shut in a fuel cut
        self.regen_active = False
        self.regen_t = 0.0
        self.soi = 0.0
        self.limp_q = False  # reduced power from rail or boost faults
        self.fuel.reset()
        self.air.reset()
        self.inputs.reset()

    @property
    def running(self) -> bool:
        return self.mode == MODE_RUN

    @property
    def limp(self) -> bool:
        return self.limp_q or self.inputs.app_failed

    @property
    def epc(self) -> bool:
        return self.inputs.epc

    @property
    def dpf_lamp(self) -> bool:
        return self.soot_est_g > self.cal.SOOT_LAMP_G

    def cyl_flow_model(self, rpm: float, boost_kpa: float, charge_c: float) -> float:
        """Air the cylinders take (g/s) at this speed and boost, from the speed-density model."""
        c = self.cal
        return c.VE_NOMINAL * c.DISPLACEMENT_M3 * (rpm / 120.0) * boost_kpa * 1000.0 / (R_AIR * (charge_c + 273.15)) \
            * 1000.0

    def exhaust_flow_m3s(self, r: Readings) -> float:
        maf = r.maf_gps if not self.inputs.maf_failed else self.cyl_flow_model(r.rpm, r.map_kpa, r.charge_c) * (
            1.0 - self.egr_rate)
        m = (maf + self.fuel.injected_gps) / 1000.0
        t = (r.egt_c[2] if not self.inputs.egt_failed[2] else self.egt_model(2)) + 273.15
        return m * R_AIR * t / (self.baro_kpa * 1000.0)

    def egt_model(self, i: int) -> float:
        """Substitute exhaust temperature when a sensor has failed."""
        base = self.ambient_est_c + (150.0 + 550.0 * clamp(self.q / 45.0, 0.0, 1.0) if self.running else 0.0)
        return base - 60.0 * i

    # ------------------------------------------------------------------ main step
    def step(self, dt: float, raw: Readings, key: str) -> Actuators:  # noqa: C901
        self.t += dt
        c = self.cal
        act = self.act
        if key not in ("on", KEY_START):
            if self.mode != MODE_OFF:
                self._power_down()
            self.cat_est_c += (self.ambient_est_c - self.cat_est_c) * lowpass_alpha(dt, 600.0)
            act.inj_main_mg = [0.0] * 4
            act.inj_pilot_mg = act.inj_post_mg = 0.0
            act.rail_metering = 0.0
            act.rail_pcv = 1.0
            act.vgt_cmd = act.egr_cmd = 0.0
            act.intake_throttle = 1.0
            act.glow = False
            act.fuel_pump = act.wb_heater = act.alternator_enable = False
            act.fan = 0
            self._last_r = raw
            return act

        if self.mode == MODE_OFF:
            self.mode = MODE_KOEO
            self.t_key = 0.0
            self.diag.power_up()
            if raw.rpm < 5.0 and abs(raw.ect_c - raw.iat_c) < 7.0:
                self.ambient_est_c = raw.iat_c
            self.preglow_s = c.PREGLOW_S(raw.ect_c) if raw.ect_c < 40.0 else 0.0
        self.t_key += dt
        self.baro_sensor_kpa = raw.baro_kpa
        self.baro_kpa += (raw.baro_kpa - self.baro_kpa) * lowpass_alpha(dt, 1.0)

        r = self.inputs.process(dt, raw, self, key)
        inp = self.inputs
        rpm = r.rpm

        # ---- synchronisation and modes
        sync_revs = c.SYNC_REVS * (2.0 if inp.cmp_failed or not raw.cmp_ok else 1.0)
        if rpm > 20.0:
            if self._revs_start is None:
                self._revs_start = r.crank_revs
            self.synced = (r.crank_revs - self._revs_start) >= sync_revs
        else:
            self._revs_start = None
            self.synced = False
        if self.mode == MODE_KOEO:
            if rpm > 30.0 and key == KEY_START:
                self.mode = MODE_CRANK
                self.ect_start = r.ect_c
                self.iat_start = r.iat_c
        elif self.mode == MODE_CRANK:
            if rpm > c.RUN_RPM and self.synced:
                self.mode = MODE_RUN
                self.t_run = 0.0
                self.diag.engine_started(r.ect_c)
            elif rpm < 20.0:
                self.mode = MODE_KOEO
        elif self.mode == MODE_RUN:
            self.t_run += dt
            if rpm < c.STALL_RPM and key != KEY_START:
                self.mode = MODE_KOEO
                self.t_run = 0.0
                self.air.reset()
                self.rail_i = self.vgt_i = self.egr_i = self.thr_i = self.post_i = 0.0
        running = self.mode == MODE_RUN
        if self._boost_prev is None:
            self._boost_prev = r.map_kpa
        self.boost_rate += ((r.map_kpa - self._boost_prev) / dt - self.boost_rate) * lowpass_alpha(dt, 0.1)
        self._boost_prev = r.map_kpa
        self.pedal_pct = clamp((r.app_d_pct - 15.0) / 72.0 * 100.0, 0.0, 100.0)
        pedal = self.pedal_pct / 100.0 if self.pedal_pct >= 1.0 else 0.0  # deadband: sensor noise is no demand
        ect = r.ect_c
        if running:
            self.km += r.vss_kmh * dt / 3600.0

        # ---- DPF: soot model, regeneration management (before the quantity: it raises the idle)
        self._dpf(dt, r, running)

        # ---- idle governor
        idle = self.air
        target = c.IDLE_BASE_RPM(ect)
        if self.regen_active:
            target = max(target, c.SERVICE_REGEN_RPM if self.service_regen else c.REGEN_IDLE_RPM)
        idle.target_rpm = target
        idle.err = target - rpm
        idle.idle_active = running and pedal < 0.01 and rpm < target + 300.0
        q_ff = c.IDLE_Q_FF(ect) + (c.DRIVE_Q_MG if self.drive_engaged else 0.0)
        if self.regen_active:
            q_ff *= target / c.IDLE_BASE_RPM(ect)
        if idle.idle_active:
            idle.i_term = clamp(idle.i_term + c.IDLE_KI * idle.err * dt, -c.IDLE_I_LIMIT, c.IDLE_I_LIMIT)
        q_idle = q_ff + c.IDLE_KP * idle.err + idle.i_term if running else 0.0
        if running and pedal < 0.01 and rpm > target + c.OVERRUN_CUT_RPM:
            q_idle = 0.0  # overrun: fuel cut
        self.q_idle = max(0.0, q_idle)

        # ---- driver's demand and the limiters
        q_max = c.MAX_Q(rpm)
        if rpm > c.GOV_START_RPM:
            q_max *= clamp((c.GOV_END_RPM - rpm) / (c.GOV_END_RPM - c.GOV_START_RPM), 0.0, 1.0)
        self.q_max = q_max
        self.q_driver = pedal ** c.PEDAL_GAMMA * c.MAX_Q(rpm)  # a pedal fault already capped the pedal itself
        maf = r.maf_gps if not inp.maf_failed else self.cyl_flow_model(rpm, r.map_kpa, r.charge_c) * (1.0 - self.egr_rate)
        air_mg = maf / (4.0 * rpm / 120.0) * 1000.0 if rpm > 200.0 else 999.0
        self.q_smoke = air_mg / (c.AFR_STOICH * c.LAMBDA_SMOKE(rpm))
        q = max(self.q_driver, self.q_idle)
        self.q_demand = min(q, q_max) if running else 0.0  # boost and EGR follow the demand, not the limited q
        q = min(q, q_max, max(self.q_smoke, self.q_idle))
        if self.tcm_torque_reduction > 0.0:
            q *= 1.0 - self.tcm_torque_reduction
        if running and self.boost_closed_loop and r.map_kpa > self.boost_set + c.OVERBOOST_KPA:
            q = min(q, c.OVERBOOST_PROTECT_Q * q_max)  # protect the turbo and the engine at once
        if self.limp:
            q = min(q, c.LIMP_Q_FRACTION * c.MAX_Q(rpm))
        if self.mode == MODE_CRANK:
            q = c.CRANK_Q(ect) if self.synced and r.rail_bar >= c.CRANK_RAIL_MIN_BAR else 0.0
        elif not running:
            q = 0.0
        if running and r.rail_bar < c.CRANK_RAIL_MIN_BAR * 0.7:
            q = 0.0  # the injectors cannot open properly
        self.q = q
        self.fuel.dfco = running and q <= 0.0
        self.fuel.rev_cut = running and rpm > c.GOV_START_RPM and q < self.q_driver - 1.0
        self.load_rel = q / c.FULL_Q_MG
        self.calc_load = clamp(q / max(c.MAX_Q(rpm), 1.0), 0.0, 1.0) if running else 0.0

        # ---- injection: pilot, main per cylinder (cylinder balance), timing
        pilot = c.PILOT_MG if q > 3.0 and rpm < c.PILOT_MAX_RPM else 0.0
        main = max(q - pilot, 0.0)
        self._balance(dt, r, running)
        act.inj_pilot_mg = pilot
        act.inj_main_mg = [0.0 if inp.dead_cyl[i] or main <= 0.0 else max(0.0, main + self.balance[i])
                           for i in range(4)]
        soi = c.SOI_BASE(rpm, q) + c.SOI_COLD_ADVANCE(ect)
        if self.regen_active and q < 20.0:
            soi -= 3.0  # retarded main: hotter exhaust while the DOC heats up
        self.soi = 2.0 if self.mode == MODE_CRANK else soi
        act.inj_soi_deg = self.soi
        act.inj_rail_ref_bar = r.rail_bar
        cycles = rpm / 120.0
        self.fuel.injected_gps = (q * 4.0 + act.inj_post_mg * 4.0) * 1.0e-3 * cycles

        # ---- rail pressure
        self._rail(dt, r, rpm, q)

        # ---- boost (VGT), EGR and the intake throttle
        self._boost(dt, r, rpm, q, running)
        self._egr(dt, r, rpm, q, running, ect)

        # ---- glow plugs
        if self.mode == MODE_KOEO:
            glow = self.t_key < self.preglow_s
        elif self.mode == MODE_CRANK:
            glow = ect < c.GLOW_MAX_ECT_C
        elif running:
            glow = self.t_run < c.POSTGLOW_S(self.ect_start) and rpm < c.POSTGLOW_MAX_RPM and q < 30.0
        else:
            glow = False
        act.glow = glow
        self.glow_lamp = self.mode == MODE_KOEO and self.t_key < self.preglow_s

        # ---- modelled DOC temperature (PID 3C): the sensor before the DPF sits right after the DOC
        self.cat_est_c = r.egt_c[2] if not inp.egt_failed[2] else self.egt_model(2)

        # ---- misc actuators
        act.fuel_pump = self.t_key < 2.0 or rpm > 20.0
        self.wb_ready = r.wb_element_c > c.WB_READY_C and r.wb_signal_ok
        act.wb_heater = running and self.t_run > c.WB_HEATER_DELAY_S
        act.alternator_enable = running
        if inp.ect_failed:
            self.fan = 2
        elif ect >= c.FAN_HIGH_ON or (self.fan == 2 and ect > c.FAN_HIGH_OFF):
            self.fan = 2
        elif ect >= c.FAN_LOW_ON or (self.fan >= 1 and ect > c.FAN_LOW_OFF):
            self.fan = 1
        else:
            self.fan = 0
        act.fan = self.fan
        self._last_r = raw
        self.diag.step(dt, r)
        return act

    # ------------------------------------------------------------------ sub-controllers
    def _rail(self, dt: float, r: Readings, rpm: float, q: float) -> None:
        c = self.cal
        act = self.act
        if self.mode == MODE_CRANK or (self.mode == MODE_RUN and self.t_run < 0.5):
            self.rail_set = c.RAIL_CRANK_BAR
        elif self.mode == MODE_RUN:
            self.rail_set = c.RAIL_SET(rpm, q)
        else:
            self.rail_set = 0.0
        if self.mode in (MODE_CRANK, MODE_RUN) and rpm > 30.0:
            cap = c.PUMP_M3_PER_REV * rpm / 60.0
            inj = self.fuel.injected_gps / 1000.0 / c.FUEL_DENSITY
            ff = (inj + c.RAIL_LEAK_M3_PER_BAR * self.rail_set) / cap if cap > 0.0 else 1.0
            err = self.rail_set - r.rail_bar
            if self.inputs.rail_failed:
                self.rail_i = 0.0
                meter = clamp(ff * 1.1, 0.0, 1.0)
            else:
                meter_raw = ff + c.RAIL_KP * err + self.rail_i
                if 0.0 < meter_raw < 1.0 or (meter_raw >= 1.0 and err < 0.0) or (meter_raw <= 0.0 and err > 0.0):
                    self.rail_i = clamp(self.rail_i + c.RAIL_KI * err * dt, -c.RAIL_I_LIMIT, c.RAIL_I_LIMIT)
                meter = clamp(meter_raw, 0.0, 1.0)
            act.rail_metering = meter
            act.rail_pcv = clamp((r.rail_bar - self.rail_set - c.PCV_OPEN_ABOVE_BAR) / 200.0, 0.0, 1.0)
            if self.rail_decay_test:
                act.rail_metering = 0.0
                act.rail_pcv = 0.0
                self.rail_i = 0.0
        else:
            act.rail_metering = 0.0
            act.rail_pcv = 0.3 if self.mode == MODE_KOEO else 1.0
            self.rail_i = 0.0

    def _boost(self, dt: float, r: Readings, rpm: float, q: float, running: bool) -> None:
        c = self.cal
        act = self.act
        if not running:
            act.vgt_cmd = 0.0 if self.mode == MODE_OFF else 0.3
            self.vgt_i = 0.0
            self.boost_set = self.baro_kpa
            self.boost_closed_loop = False
            return
        qd = max(q, self.q_demand)
        self.boost_set = c.BOOST_SET(rpm, qd) * self.baro_kpa / 101.3
        ff = c.VGT_FF(rpm, qd)
        self.boost_closed_loop = self.boost_set > c.BOOST_CLOSED_LOOP_MIN_KPA and not self.inputs.boost_failed
        if self.boost_closed_loop:
            err = self.boost_set - r.map_kpa
            raw = ff + c.VGT_KP * err + self.vgt_i - c.VGT_KD * max(self.boost_rate, 0.0)
            if c.VGT_MIN < raw < c.VGT_MAX or (raw >= c.VGT_MAX and err < 0.0) or (raw <= c.VGT_MIN and err > 0.0):
                self.vgt_i = clamp(self.vgt_i + c.VGT_KI * err * dt, -c.VGT_I_LIMIT, c.VGT_I_LIMIT)
            vgt = clamp(raw, c.VGT_MIN, c.VGT_MAX)
        else:
            self.vgt_i *= 1.0 - dt / 2.0
            vgt = clamp(ff, c.VGT_MIN, c.VGT_MAX)
        if self.inputs.boost_failed or self.limp_q:
            vgt = min(vgt, 0.35)  # safe: vanes open, little boost
        act.vgt_cmd = vgt

    def _egr(self, dt: float, r: Readings, rpm: float, q: float, running: bool, ect: float) -> None:
        c = self.cal
        act = self.act
        allowed = running and ect > c.EGR_MIN_ECT_C and not self.regen_active and not self.limp \
            and not self.inputs.maf_failed and self.t_run > 3.0 and not self.egr_intrusive_close
        self.egr_rate = c.EGR_RATE(rpm, max(q, self.q_demand)) if allowed else 0.0
        if r.charge_c > c.EGR_MAX_CHARGE_C:
            self.egr_rate *= clamp(1.0 - (r.charge_c - c.EGR_MAX_CHARGE_C) / 20.0, 0.0, 1.0)
        model = self.cyl_flow_model(rpm, r.map_kpa, r.charge_c) if running else 0.0
        self.maf_set = model * (1.0 - self.egr_rate)
        if self.egr_rate > 0.0 and model > 1.0:
            err = (r.maf_gps - self.maf_set) / max(self.maf_set, 1.0)  # too much fresh air: more EGR
            ff = c.EGR_FF_GAIN * self.egr_rate
            raw = ff + c.EGR_KP * err + self.egr_i
            if 0.0 < raw < 1.0 or (raw >= 1.0 and err < 0.0) or (raw <= 0.0 and err > 0.0):
                self.egr_i = clamp(self.egr_i + c.EGR_KI * err * dt, -c.EGR_I_LIMIT, c.EGR_I_LIMIT)
            egr = clamp(raw, 0.0, 1.0)
            # valve wide open and still too much air: close the intake throttle a little to pull more EGR
            if raw >= 1.0 and err > 0.02:
                self.thr_i = clamp(self.thr_i + c.THROTTLE_KI * err * dt, 0.0, 1.0 - c.THROTTLE_MIN)
            else:
                self.thr_i = max(0.0, self.thr_i - 0.3 * dt)
        else:
            egr = 0.0
            self.egr_i *= 1.0 - dt
            self.thr_i = max(0.0, self.thr_i - 0.5 * dt)
        thr = 1.0 - self.thr_i
        if self.regen_active and q < 15.0:
            thr = min(thr, 0.55)  # less air through the engine: hotter exhaust during a regeneration
        act.egr_cmd = egr
        act.intake_throttle = thr if running else 1.0
        self.air.throttle = act.intake_throttle

    def _balance(self, dt: float, r: Readings, running: bool) -> None:
        """Cylinder balance at idle: trim each injector until the crank speeds up equally after every firing."""
        c = self.cal
        idle = self.air
        steady = running and idle.idle_active and r.vss_kmh < 1.0 and self.t_run > 8.0 and abs(idle.err) < 60.0
        if not steady:
            return
        mean = sum(r.cyl_speed_dev) / 4.0
        for i in range(4):
            self.balance[i] = clamp(self.balance[i] - c.BALANCE_KI * (r.cyl_speed_dev[i] - mean) * dt,
                                    -c.BALANCE_LIMIT_MG, c.BALANCE_LIMIT_MG)
        avg = sum(self.balance) / 4.0
        self.balance = [b - avg for b in self.balance]  # corrections share out, the idle governor keeps the total

    def _dpf(self, dt: float, r: Readings, running: bool) -> None:
        c = self.cal
        inp = self.inputs
        act = self.act
        t_dpf = r.egt_c[2] if not inp.egt_failed[2] else self.egt_model(2)
        lam = r.wb_lambda if not inp.wb_failed else 2.0
        # soot model: what the engine makes (more when it smokes) minus what burns
        if running:
            smoke = clamp((1.45 - lam) / 0.35, 0.0, 2.0)
            made = c.SOOT_PER_FUEL * self.fuel.injected_gps * (1.0 + 25.0 * smoke * smoke)
            passive = self.soot_model_g * clamp((t_dpf - 250.0) / 200.0, 0.0, 1.0) / 40000.0
            active = self.soot_model_g / 450.0 * 2.0 ** ((t_dpf - 600.0) / 25.0) if t_dpf > 520.0 else 0.0
            self.soot_model_g = max(0.0, self.soot_model_g + dt * (made - passive - active))
        # the differential pressure tells how loaded it really is (needs some flow)
        flow = self.exhaust_flow_m3s(r)
        est = self.soot_model_g
        if running and not inp.dp_failed and flow > c.DPF_DP_MIN_FLOW_M3S:
            from_dp = (r.dpf_dp_kpa / flow - c.DPF_K_CLEAN - c.DPF_K_ASH_G) / c.DPF_K_SOOT
            self._soot_dp = getattr(self, "_soot_dp", from_dp)
            self._soot_dp += (from_dp - self._soot_dp) * lowpass_alpha(dt, 5.0)
            est = max(est, self._soot_dp)
        self.soot_est_g = est

        # regeneration
        if not running:
            if self.regen_active:
                self.regen_active = False  # interrupted: resumes on a later drive
            act.inj_post_mg = 0.0
            self.post_i = 0.0
            return
        want = est > c.SOOT_REGEN_START_G or self.service_regen
        ok_to_start = r.ect_c > 60.0 and (r.vss_kmh > c.REGEN_MIN_KMH or self.service_regen)
        if not self.regen_active and want and ok_to_start:
            self.regen_active = True
            self.regen_t = 0.0
            self.regen_count += 1
            self.regen_km = (self.regen_km + [self.km])[-3:]
        if self.regen_active:
            self.regen_t += dt
            if est < c.SOOT_REGEN_END_G or self.regen_t > c.REGEN_MAX_S:
                self.regen_active = False
                self.service_regen = False
                self.soot_model_g = min(self.soot_model_g, est)
        if self.regen_active and r.egt_c[1] > c.REGEN_MIN_DOC_C - 40.0 and self.cat_est_c > c.REGEN_MIN_DOC_C - 60.0:
            err = c.REGEN_TARGET_C - t_dpf
            raw = c.REGEN_POST_KP * err + self.post_i
            if 0.0 < raw < c.REGEN_POST_MAX_MG or (raw >= c.REGEN_POST_MAX_MG and err < 0.0) \
                    or (raw <= 0.0 and err > 0.0):
                self.post_i = clamp(self.post_i + c.REGEN_POST_KI * err * dt, 0.0, c.REGEN_POST_MAX_MG)
            act.inj_post_mg = clamp(raw, 0.0, c.REGEN_POST_MAX_MG)
        else:
            act.inj_post_mg = 0.0
            self.post_i = 0.0 if not self.regen_active else self.post_i

    def start_service_regen(self) -> bool:
        """Scan-tool service function: regenerate now, standing still (engine running, warm, in neutral)."""
        if self.mode != MODE_RUN:
            return False
        self.service_regen = True
        return True

    # ------------------------------------------------------------------ OBD view
    def obd_values(self, r: Readings | None = None) -> dict:  # noqa: C901
        r = r or self._last_r
        d = self.diag
        c = self.cal
        running = self.mode == MODE_RUN
        rpm = r.rpm if r.rpm > 30.0 else 0.0
        boost = r.map_kpa
        egr_err = (self.act.egr_cmd - r.egr_pos) / max(self.act.egr_cmd, 0.01) * 100.0 if self.act.egr_cmd > 0.02 else 0.0
        trig = clamp(self.soot_est_g / c.SOOT_REGEN_START_G * 100.0, 0.0, 100.0)
        n_regen = len(self.regen_km)
        avg_km = (self.regen_km[-1] - self.regen_km[0]) / (n_regen - 1) if n_regen > 1 else 0.0
        return {
            "running": running,
            "fuel_type": 0x04,
            "o2_present": 0x01,
            "rpm": rpm,
            "mon01": d.readiness_pid01(),
            "mon41": d.readiness_pid41(),
            "fuel_status": 0,
            "calc_load": self.calc_load * 100.0,
            "abs_load": self.load_rel * 100.0,
            "ect": r.ect_c,
            "stft": 0.0,
            "ltft": 0.0,
            "map": min(boost, 255.0),
            "vss": r.vss_kmh,
            "spark": 0.0,
            "iat": r.iat_c,
            "maf": r.maf_gps,
            "tps_a": r.intake_throttle_pos * 100.0,
            "tps_b": 0.0,
            "tps_rel": r.intake_throttle_pos * 100.0,
            "app_d": r.app_d_pct,
            "app_e": r.app_e_pct,
            "throttle_cmd": self.act.intake_throttle * 100.0,
            "nb_volts": 0.45,
            "nb_ready": False,
            "nb_trim_pct": 0.0,
            "wb_ready": self.wb_ready,
            "wb_lambda": r.wb_lambda,
            "wb_pump_ma": r.wb_pump_ma,
            "lambda_cmd": 0.0,
            "obd_standard": 0x06,
            "run_time": self.t_run if running else 0.0,
            "dist_mil": d.dist_mil_km,
            "dist_clear": d.dist_since_clear_km,
            "time_mil": d.time_mil_s / 60.0,
            "time_clear": d.time_since_clear_s / 60.0,
            "warmups": d.warmups_since_clear,
            "purge": 0.0,
            "fuel_level": r.fuel_level_pct,
            "evap_pa": 0.0,
            "baro": self.baro_kpa,
            "cat_temp": self.cat_est_c,
            "vbatt": r.vbatt,
            "ambient": self.ambient_est_c,
            "oil": r.oil_c,
            "fuel_rate": self.fuel.injected_gps * 3.6 / 0.83 if running else 0.0,
            # diesel (DESIGN §17.6)
            "rail_kpa": max(0.0, r.rail_bar * 100.0),
            "rail_set_kpa": self.rail_set * 100.0,
            "fuel_temp": r.fuel_temp_c,
            "egr_cmd": self.act.egr_cmd * 100.0,
            "egr_act": clamp(r.egr_pos, 0.0, 1.0) * 100.0,
            "egr_err": egr_err,
            "egr_temp": r.charge_c + (0.35 * max(0.0, r.egt_c[0] - r.charge_c) if r.egr_pos > 0.02 else 0.0),
            "intake_cmd": self.act.intake_throttle * 100.0,
            "intake_act": r.intake_throttle_pos * 100.0,
            "soi": self.soi if running else 0.0,
            "boost_set": self.boost_set,
            "boost": boost,
            "boost_closed_loop": self.boost_closed_loop,
            "vgt_cmd": self.act.vgt_cmd * 100.0,
            "vgt_act": clamp(r.vgt_pos, 0.0, 1.0) * 100.0,
            "turbo_in_c": r.iat_c,
            "turbo_out_c": r.charge_c,
            "turbine_in_c": r.egt_c[0],
            "turbine_out_c": r.egt_c[1],
            "charge_c": r.charge_c,
            "egt": tuple(r.egt_c),
            "dpf_dp": r.dpf_dp_kpa,
            "dpf_in_kpa": self.baro_kpa + max(r.dpf_dp_kpa, 0.0),
            "dpf_out_kpa": self.baro_kpa,
            "dpf_in_c": r.egt_c[2],
            "dpf_out_c": r.egt_c[2] - 15.0 if running else r.egt_c[2],
            "regen": self.regen_active,
            "regen_trigger": trig,
            "regen_avg_km": avg_km,
            "q_mg": self.q if running else 0.0,
            "glow_lamp": self.glow_lamp,
            "mode01_pids": DIESEL_PIDS,
            "freeze_pids": DIESEL_FREEZE_PIDS,
            "iumpr_pid": 0x0B,
            **self._torque_pids(r, running),
        }

    def _torque_pids(self, r: Readings, running: bool) -> dict:
        c = self.cal
        k = 4.0 * 1.0e-6 * c.LHV_J_PER_KG * c.ETA_IND / (4.0 * math.pi)  # Nm per mg/stroke
        ind = self.q * k if running else 0.0
        fric = fmep_diesel_bar(r.rpm) * 1.0e5 * c.DISPLACEMENT_M3 / (4.0 * math.pi) if running else 0.0
        act = ind / c.REF_TORQUE_NM * 100.0
        demand = self.q_driver * k / c.REF_TORQUE_NM * 100.0 if running else 0.0
        if self.gearbox == "automatic":
            sup, state = 0x02, 0x02 if self.drive_engaged else 0x00
        else:
            sup, state = 0x04, 0x00 if r.neutral_switch or r.clutch_switch else 0x04
        sup |= 0x08  # glow-plug lamp status supported
        if self.glow_lamp:
            state |= 0x08
        return {"drv_torque_pct": min(max(demand, act), 130.0), "act_torque_pct": act, "ref_torque_nm": c.REF_TORQUE_NM,
                "fric_torque_pct": fric / c.REF_TORQUE_NM * 100.0, "aux_io": (sup, state)}

    # ------------------------------------------------------------------ keep-alive memory
    def export_kam(self) -> dict:
        return {"balance": list(self.balance), "soot_model_g": self.soot_model_g, "regen_km": list(self.regen_km),
                "km": self.km, "regen_count": self.regen_count, "baro_kpa": self.baro_kpa,
                "diag": self.diag.export_kam()}

    def import_kam(self, d: dict) -> None:
        if "balance" in d:
            self.balance = [float(x) for x in d["balance"]][:4]
        if "soot_model_g" in d:
            self.soot_model_g = self.soot_est_g = float(d["soot_model_g"])
        self.regen_km = [float(x) for x in d.get("regen_km", [])]
        self.km = float(d.get("km", 0.0))
        self.regen_count = int(d.get("regen_count", 0))
        if "baro_kpa" in d:
            self.baro_kpa = float(d["baro_kpa"])
        if "diag" in d:
            self.diag.load_kam(d["diag"])


__all__ = ["DieselECM", "DIESEL_PIDS", "DIESEL_FREEZE_PIDS", "Calibration"]
