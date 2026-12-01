# SPDX-License-Identifier: GPL-3.0-or-later
"""Sensor layer of the diesel (DESIGN §17.4): the plant's true state as the diesel ECU's sensors report it."""

from __future__ import annotations

from ..core.signals import Actuators, DriverInputs, Readings
from ..core.tables import clamp, lowpass_alpha
from . import transfer as tf
from .faults import OPEN, SHORT_GND, SHORT_V
from .sensors import Sensors, poisson, wideband_pump_ma

DIESEL_CHANNELS = ("maf", "boost", "iat", "ect", "app_d", "app_e", "wb", "ckp", "cmp", "fuel_level", "vss", "rail",
                   "dpf_dp", "egt1", "egt2", "egt3", "fuel_temp", "charge", "egr_pos", "tss", "oss", "tft", "range")


class DieselSensors(Sensors):
    def __init__(self, rng):
        super().__init__(rng)
        self._rail = 0.0
        self._dp = 0.0
        self._egt = [15.0, 15.0, 15.0]
        self._fuel_t = 15.0
        self._charge = 15.0
        # Fault hooks (pipes and driver stages; circuit faults go through ``faults``)
        self.dpf_pipe_off = False  # upstream pipe off: both ports see the same pressure
        self.dpf_pipe_blocked = False  # condensate frozen in the pipe: the reading stops moving
        self.metering_circuit_failed = False
        self.vgt_circuit_failed = False
        self.egr_circuit_failed = False
        self.injector_circuit_failed = [False] * 4

    def update(self, dt: float, plant, act: Actuators, drv: DriverInputs) -> Readings:  # noqa: C901
        g = self.rng.gauss
        r = self.r
        th = plant.thermal
        a = plant.air
        ex = plant.exhaust
        if not self._init:
            self._ect = th.coolant_c
            self._iat = th.iat_c
            self._oil = th.oil_c
            self._wb_elem = ex.egt_c
            self._egt = [ex.egt_c, ex.t4_c, ex.cat_c]
            self._fuel_t = th.iat_c
            self._charge = a.t2_k - 273.15
            self._rail = plant.rail.bar
            self._init = True

        # MAF (hot film after the air filter, before the compressor)
        true_maf = a.air_flow * 1000.0 * plant.spec.maf_gain
        self._maf += (true_maf - self._maf) * lowpass_alpha(dt, 0.015)
        maf = max(0.0, self._maf * (1.0 + g(0.0, 0.006)) + g(0.0, 0.03))
        if self.maf_contamination:
            maf *= 1.0 - self.maf_contamination * (0.5 + 0.5 * min(1.0, maf / 40.0))
        r.maf_v = self._wire("maf", tf.maf_to_v(max(0.0, self._sig("maf", maf, dt)), tf.DIESEL_MAF_FULL))
        r.maf_gps = tf.v_to_maf(r.maf_v, tf.DIESEL_MAF_FULL)

        # Boost pressure + charge air temperature (one housing in the intake manifold)
        boost = self._sig("boost", a.p2 / 1000.0 + g(0.0, 0.3), dt)
        r.map_v = self._wire("boost", tf.boost_to_v(boost))
        r.map_kpa = tf.v_to_boost(r.map_v)
        self._charge += (a.t2_k - 273.15 - self._charge) * lowpass_alpha(dt, 3.0)
        r.charge_v = self._wire("charge", tf.ntc_to_v(self._sig("charge", self._charge, dt)))
        r.charge_c = tf.v_to_ntc(r.charge_v)

        self._iat += (th.iat_c - self._iat) * lowpass_alpha(dt, 4.0)
        r.iat_v = self._wire("iat", tf.ntc_to_v(self._sig("iat", self._iat + g(0.0, 0.05), dt)))
        r.iat_c = tf.v_to_ntc(r.iat_v)
        self._ect += (th.coolant_c - self._ect) * lowpass_alpha(dt, 3.0)
        r.ect_v = self._wire("ect", tf.ntc_to_v(self._sig("ect", self._ect + g(0.0, 0.05), dt)))
        r.ect_c = tf.v_to_ntc(r.ect_v)
        self._oil += (th.oil_c - self._oil) * lowpass_alpha(dt, 5.0)
        r.oil_c = self._oil
        fuel_t = plant.env.ambient_c + 0.3 * (th.underhood_c - plant.env.ambient_c) + 0.012 * plant.rail.bar \
            * clamp(plant.engine.rpm / 800.0, 0.0, 1.0)
        self._fuel_t += (fuel_t - self._fuel_t) * lowpass_alpha(dt, 60.0)
        r.fuel_temp_v = self._wire("fuel_temp", tf.ntc_to_v(self._sig("fuel_temp", self._fuel_t, dt)))
        r.fuel_temp_c = tf.v_to_ntc(r.fuel_temp_v)

        pedal = clamp(drv.pedal, 0.0, 1.0)
        r.app_d_v = self._wire("app_d", tf.app_d_to_v(self._sig("app_d", pedal, dt)) + g(0.0, 0.002))
        r.app_e_v = self._wire("app_e", tf.app_e_to_v(self._sig("app_e", pedal, dt)) + g(0.0, 0.002))
        r.app_d_pct = r.app_d_v / tf.VREF * 100.0
        r.app_e_pct = r.app_e_v / tf.VREF * 100.0
        # the intake throttle reports on the TPS channel (single track)
        r.intake_throttle_pos = a.throttle
        r.tps_a_v = tf.tps_a_to_v(a.throttle) + g(0.0, 0.002)
        r.tps_a_pct = r.tps_a_v / tf.VREF * 100.0
        r.tps_b_v = tf.VREF - r.tps_a_v
        r.tps_b_pct = r.tps_b_v / tf.VREF * 100.0

        rpm = plant.engine.rpm
        ckp_bad = "ckp" in self.faults
        r.ckp_ok = not ckp_bad
        r.rpm = 0.0 if ckp_bad else rpm + (g(0.0, 2.0) if rpm > 100.0 else 0.0)
        if not ckp_bad:
            r.crank_revs = plant.engine.revs
        r.cmp_ok = "cmp" not in self.faults
        r.cam_active = r.cmp_ok and rpm > 50.0

        # Rail pressure (fast piezo-resistive sensor)
        self._rail += (plant.rail.bar - self._rail) * lowpass_alpha(dt, 0.005)
        r.rail_v = self._wire("rail", tf.rail_to_v(self._sig("rail", self._rail + g(0.0, 2.0), dt)))
        r.rail_bar = tf.v_to_rail(r.rail_v)

        # DPF differential pressure (pipes to both sides of the filter)
        dp = 0.0 if self.dpf_pipe_off else ex.dp_kpa
        if not self.dpf_pipe_blocked:
            self._dp += (dp - self._dp) * lowpass_alpha(dt, 0.2)
        r.dpf_dp_v = self._wire("dpf_dp", tf.dp_to_v(self._sig("dpf_dp", self._dp + g(0.0, 0.03), dt)))
        r.dpf_dp_kpa = tf.v_to_dp(r.dpf_dp_v)

        # Exhaust temperatures: before the turbo, before the DOC, before the DPF (after the DOC)
        trues = (ex.egt_c, ex.t4_c, ex.cat_c)
        taus = (1.5, 2.5, 3.0)
        egt = []
        volts = []
        for i in range(3):
            self._egt[i] += (trues[i] - self._egt[i]) * lowpass_alpha(dt, taus[i])
            name = f"egt{i + 1}"
            v = self._wire(name, tf.egt_to_v(self._sig(name, self._egt[i] + g(0.0, 0.5), dt)))
            volts.append(v)
            egt.append(tf.v_to_egt(v))
        r.egt_v, r.egt_c = volts, egt

        # Actuator position sensors and driver stages
        r.egr_pos_v = self._wire("egr_pos", tf.pos_to_v(self._sig("egr_pos", a.egr, dt)) + g(0.0, 0.002))
        r.egr_pos = clamp(tf.v_to_pos(r.egr_pos_v), -0.1, 1.1)
        r.vgt_pos = a.vgt + g(0.0, 0.003)
        r.metering_ok = not self.metering_circuit_failed
        r.vgt_ok = not self.vgt_circuit_failed
        r.egr_ok = not self.egr_circuit_failed
        r.injector_ok = [not f for f in self.injector_circuit_failed]
        r.glow_ok = [not f for f in plant.glow.failed]
        r.glow_module_ok = not plant.glow.module_failed
        r.coil_ok = [True] * 4
        r.knock_ok = True
        r.knock = 0.0
        r.fan_ok = not th.fan_failed

        # Wideband O2 before the DOC (diesel exhaust is lean: reads up to free air)
        powered = drv.ecu_powered
        heat = act.wb_heater and powered and not self.wb_heater_failed
        if heat:
            self._wb_elem += (780.0 - self._wb_elem) * lowpass_alpha(dt, 5.5)
        else:
            self._wb_elem += (0.8 * ex.egt_c - self._wb_elem) * lowpass_alpha(dt, 20.0)
        r.wb_element_c = self._wb_elem
        r.wb_heater_ok = not self.wb_heater_failed
        gas = min(ex.lambda_b1s1, 4.0)
        self._wb_lambda += (gas - self._wb_lambda) * lowpass_alpha(dt, 0.10)
        wb = self._sig("wb", self._wb_lambda * (1.0 + g(0.0, 0.002)), dt)
        r.wb_signal_ok = not self._circuit_bad("wb")
        r.wb_lambda = clamp(wb, 0.6, 4.0) if r.wb_signal_ok else 4.0
        r.wb_pump_ma = wideband_pump_ma(r.wb_lambda)
        r.nb_volts = 0.45
        r.nb_heater_ok = True

        r.baro_kpa = plant.env.baro_kpa + g(0.0, 0.1)
        r.vbatt = plant.elec.bus_v + g(0.0, 0.02)
        r.vss_kmh = 0.0 if "vss" in self.faults else abs(plant.vehicle_kmh)
        lvl = self._sig("fuel_level", plant.fuel_l / plant.tank_l * 100.0 + g(0.0, 0.2), dt)
        r.fuel_level_v = self._wire("fuel_level", tf.level_to_v(lvl))
        r.fuel_level_pct = clamp(tf.v_to_level(r.fuel_level_v), 0.0, 100.0)
        r.tank_v, r.tank_pa = 2.5, 0.0
        r.brake_switch = drv.brake > 0.02
        r.clutch_switch = drv.clutch > 0.8
        r.neutral_switch = plant.vehicle.auto is None and plant.vehicle.gear == 0

        # Crankshaft: misfire counts and the per-cylinder speed deviation used for cylinder balance
        events = rpm / 120.0 * dt
        mis = plant.engine.misfire
        if not ckp_bad:
            r.misfire_counts = [c + poisson(self.rng, mis[i] * events) for i, c in enumerate(r.misfire_counts)]
            work = plant.engine.cyl_work
            mean = sum(work) / 4.0
            if mean > 1.0 and rpm < 1400.0:
                r.cyl_speed_dev = [120.0 * (w - mean) / mean + g(0.0, 1.0) for w in work]
            else:
                r.cyl_speed_dev = [0.0] * 4
        return r


__all__ = ["DieselSensors", "DIESEL_CHANNELS", "OPEN", "SHORT_GND", "SHORT_V"]
