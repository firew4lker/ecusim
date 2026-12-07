# SPDX-License-Identifier: GPL-3.0-or-later
"""Simulation loop: driver -> sensors -> ECU -> plant, at a fixed 10 ms step (DESIGN §3.2)."""

from __future__ import annotations

import random
from typing import Callable

from dataclasses import replace

from .calib.engines import DEFAULT_ENGINE, ENGINES, ecu_calibration, engine_spec, variant
from .core.signals import KEY_ON, KEY_START, DriverInputs, Environment
from .ecu.ecm import ECM, MODE_RUN
from .faults.manager import FaultManager
from .plant import Plant
from .plant.automatic import AutomaticGearbox
from .sensors.sensors import Sensors
from .tcm import TCM

DT = 0.01


GEARBOXES = ("manual", "automatic")


class Simulator:
    def __init__(self, ambient_c: float = 15.0, baro_kpa: float = 101.3, seed: int = 1, gearbox: str = "manual",
                 engine: str = DEFAULT_ENGINE):
        if engine not in ENGINES:
            raise ValueError(f"engine must be one of {ENGINES}")
        hybrid = variant(engine).family == "hybrid"
        if gearbox not in GEARBOXES and not (hybrid and gearbox == "ecvt"):
            raise ValueError(f"gearbox must be one of {GEARBOXES}")
        self.gearbox = gearbox
        self.engine = engine
        self.variant = v = variant(engine)
        self.dt = DT
        self.t = 0.0
        self.rng = random.Random(seed)
        self.env = Environment(ambient_c=ambient_c, baro_kpa=baro_kpa)
        self.family = v.family
        diesel = v.family == "diesel"
        if hybrid:
            self.gearbox = gearbox = "ecvt"  # the power split is the transmission (DESIGN §18.1)
        if diesel:
            from .plant.diesel import DieselPlant

            self.plant = DieselPlant(self.env, self.rng, DT, spec=engine_spec(engine))
        elif hybrid:
            from .plant.hybrid import HybridPlant

            self.plant = HybridPlant(self.env, self.rng, DT, spec=engine_spec(engine), hybrid=v.hybrid)
        else:
            self.plant = Plant(self.env, self.rng, DT, spec=engine_spec(engine))
        veh = self.plant.vehicle
        veh.spec = replace(veh.spec, clutch_max_nm=v.clutch_max_nm,
                           final_drive=v.final_drive if v.final_drive is not None else veh.spec.final_drive,
                           mass_kg=v.vehicle_mass_kg if v.vehicle_mass_kg is not None else veh.spec.mass_kg)
        self.tcm: TCM | None = None
        if gearbox == "automatic":
            veh.auto = AutomaticGearbox(k_stall=v.converter_k, gear_clutch_nm=v.gear_clutch_nm)
            self.tcm = TCM(upshift_rpm=v.tcm_upshift_rpm, shift_scale=v.tcm_shift_scale)
        self.plant.soak(ambient_c)
        if diesel:
            from .ecu.diesel.ecm import DieselECM
            from .sensors.diesel import DieselSensors

            self.sensors = DieselSensors(self.rng)
            self.ecu = DieselECM(cal=ecu_calibration(engine))
        elif hybrid:
            from .sensors.hybrid import HybridSensors

            self.sensors = HybridSensors(self.rng)
            self.ecu = ECM(cal=ecu_calibration(engine))
            self.ecu.hybrid = True
        else:
            self.sensors = Sensors(self.rng)
            self.ecu = ECM(cal=ecu_calibration(engine))
        self.ecu.gearbox = gearbox
        self.driver = DriverInputs()
        self.faults = FaultManager()
        self.readings = self.sensors.update(DT, self.plant, self.ecu.act, self.driver)
        self._start_req: tuple[float, float] | None = None
        self.selector_refused_t = -10.0  # last time the shift interlock refused leaving P
        self.hcm = self.bms = None
        if hybrid:
            from .bms import BMS
            from .hcm import HCM

            self.hcm = HCM(v.hybrid)
            self.bms = BMS(v.hybrid)

    # ------------------------------------------------------------------ stepping
    def step(self) -> None:
        if self._start_req is not None:
            self._advance_start()
        f = self.faults
        if f.active or f._applied or self.sensors.faults:
            f.apply(self)
        self.readings = self.sensors.update(self.dt, self.plant, self.ecu.act, self.driver)
        tcm = self.tcm
        if tcm is not None:
            # powertrain bus, one step late like a real CAN message: torque reduction and drive state to the ECM
            self.ecu.tcm_torque_reduction = tcm.torque_reduction
            self.ecu.drive_engaged = tcm.in_drive
        act = self.ecu.step(self.dt, self.readings, self.driver.key)
        if tcm is not None:
            tr = self.sensors.update_tcm(self.dt, self.plant, self.driver)
            cmd = tcm.step(self.dt, tr, self.driver, self.driver.key, self.readings.rpm, self.ecu.pedal_pct,
                           self.ecu.mode == MODE_RUN, self.readings.ect_c)
            self.plant.vehicle.auto.command(cmd, self.plant.engine.rpm)
            self.ecu.diag.dtc.follow_request("P0700", tcm.mil and self.driver.ecu_powered)
        hcm = self.hcm
        if hcm is not None:
            # the hybrid's modules: the BMS (battery, contactors) and the HCM (the powertrain's master)
            hr = self.sensors.update_hybrid(self.dt, self.plant, self.driver)
            key = self.driver.key
            self.bms.step(self.dt, hr, key, hcm.want_ready, self.plant.charger_kw)
            cmd = hcm.step(self.dt, hr, self.driver, key, self.ecu, self.bms, self.readings.rpm,
                           self.readings.vss_kmh)
            self.plant.cmd = cmd
            self.ecu.drive_engaged = hcm.ready and self.driver.selector in ("D", "B", "R")
        self.plant.step(self.dt, act, self.driver)
        self.t += self.dt

    def run(self, seconds: float, every: Callable[["Simulator"], None] | None = None) -> None:
        n = int(round(seconds / self.dt))
        for _ in range(n):
            self.step()
            if every is not None:
                every(self)

    # ------------------------------------------------------------------ driver helpers
    def start_engine(self, prime_s: float = 1.0, max_crank_s: float = 5.0) -> float:
        """Key on, wait for the pump prime, crank until the ECU reports the engine running.

        Returns the cranking time in seconds, or ``-1`` if the engine did not start.
        """
        self.driver.key = KEY_ON
        self.run(prime_s)
        brake = self.driver.brake
        if self.hcm is not None:
            self.driver.brake = max(brake, 0.5)  # a hybrid needs the brake pressed to become READY
        self.driver.key = KEY_START
        t0 = self.t
        while self.t - t0 < max_crank_s:
            self.step()
            if self.started:
                break
        crank = self.t - t0
        self.driver.key = KEY_ON
        self.driver.brake = brake
        return crank if self.started else -1.0

    @property
    def started(self) -> bool:
        """Engine running; for a hybrid: READY (the engine starts and stops on its own)."""
        return self.hcm.ready if self.hcm is not None else self.ecu.mode == MODE_RUN

    def request_start(self, prime_s: float = 1.0, max_crank_s: float = 5.0) -> None:
        """Non-blocking start: key on, wait for the prime, crank until running (or give up)."""
        if self.started:
            return
        self.driver.key = KEY_ON
        self._start_req = (self.t + prime_s, self.t + prime_s + max_crank_s)

    def _advance_start(self) -> None:
        t_crank, t_give_up = self._start_req
        if self.started or self.t >= t_give_up or self.driver.key not in (KEY_ON, KEY_START):
            if self.driver.key == KEY_START:
                self.driver.key = KEY_ON
            self._start_req = None
        elif self.t >= t_crank:
            self.driver.key = KEY_START

    # ------------------------------------------------------------------ observation
    def snapshot(self) -> dict[str, float]:
        if self.family == "diesel":
            return self._diesel_snapshot()
        p = self.plant
        e = self.ecu
        r = self.readings
        f = e.fuel
        return {
            "t": self.t,
            "mode": {"off": 0, "koeo": 1, "crank": 2, "run": 3}[e.mode],
            "rpm": p.engine.rpm,
            "rpm_target": e.air.target_rpm,
            "kmh": p.vehicle.kmh,
            "gear": float(p.vehicle.gear),
            "clutch": self.driver.clutch * 100.0,
            "brake": self.driver.brake * 100.0,
            "clutch_locked": float(p.vehicle.locked),
            "clutch_torque": p.vehicle.clutch_torque,
            "odometer_km": p.vehicle.odometer_m / 1000.0,
            "trip_km": p.vehicle.trip_m / 1000.0,
            "key": float({"off": 0, "acc": 1, "on": 2, "start": 3}[self.driver.key]),
            "starter": float(p.starter_engaged),
            "alt_a": p.elec.alt_a,
            "shift_refused": float(p.vehicle.last_shift_refused),
            "handbrake": float(self.driver.handbrake),
            "lights": float(self.driver.lights),
            "ac": float(self.driver.ac),
            "ambient_c": self.env.ambient_c,
            "fuel_pct": p.fuel_l / p.tank_l * 100.0,
            "mil": float(max(e.diag.mil, int(bool(self.hcm and (self.hcm.mil or self.bms.mil))))),
            "epc": float(e.epc),
            "limp": float(e.limp),
            "knock_retard": max(e.spark.knock_retard),
            "purge_pct": e.act.purge_duty * 100.0,
            "tank_pa": r.tank_pa,
            "canister": p.evap.canister_load,
            "faults_active": float(len(self.faults.active)),
            "fuel_l": p.fuel_l,
            "pedal": self.driver.pedal * 100.0,
            "throttle_pct": p.air.throttle * 100.0,
            "tps_a_pct": r.tps_a_pct,
            "map_kpa": r.map_kpa,
            "maf_gps": r.maf_gps,
            "maf_true_gps": p.air.throttle_flow * 1000.0,
            "cyl_flow_gps": p.air.cyl_flow * 1000.0,
            "calc_load_pct": e.calc_load * 100.0,
            "abs_load_pct": e.load_rel * 100.0,
            "ect_c": r.ect_c,
            "coolant_true_c": p.thermal.coolant_c,
            "oil_c": p.thermal.oil_c,
            "iat_c": r.iat_c,
            "thermostat": p.thermal.thermostat,
            "fan": float(e.fan),
            "spark_deg": e.act.spark_deg,
            "mbt_deg": p.mbt,
            "pw_ms": f.pw_ms,
            "fuel_status": float(f.status),
            "lambda_cmd": f.lambda_cmd,
            "lambda_wb": r.wb_lambda,
            "lambda_true": p.exhaust.lambda_port,
            "lambda_comb": sum(p.engine.lambda_comb) / 4.0,
            "stft_pct": f.stft * 100.0,
            "ltft_pct": f.ltft_active * 100.0,
            "dtrim": f.dtrim,
            "wb_ready": float(e.wb_ready),
            "nb_ready": float(e.nb_ready),
            "nb_volts": r.nb_volts,
            "cat_c": p.exhaust.cat_c,
            "cat_est_c": e.cat_est_c,
            "egt_c": p.exhaust.egt_c,
            "osc_state": p.exhaust.osc_state,
            "cat_heat": e.cat_heat,
            "vbatt": r.vbatt,
            "torque_ind": p.engine.torque_ind,
            "torque_brake": p.engine.torque_brake,
            "vvt_deg": p.cam_deg,
            "dfco": float(f.dfco),
            "pe": float(f.pe),
            # for the engine sound (ecusim/sound): per-cylinder combustion and audible faults
            **{f"cyl_strength_{i + 1}": p.engine.cyl_strength[i] for i in range(4)},
            **{f"cyl_misfire_{i + 1}": p.engine.misfire[i] for i in range(4)},
            "knock_int": p.engine.knock_intensity,
            "leak_gps": p.air.leak_flow * 1000.0,
            "exh_leak": p.exhaust.pre_sensor_leak,
            "fuel_pump": float(e.act.fuel_pump),
            **self._transmission_snapshot(),
            **self._hybrid_snapshot(),
        }

    def _common_snapshot(self) -> dict[str, float]:
        p, e, r = self.plant, self.ecu, self.readings
        return {
            "t": self.t,
            "mode": {"off": 0, "koeo": 1, "crank": 2, "run": 3}[e.mode],
            "rpm": p.engine.rpm,
            "rpm_target": e.air.target_rpm,
            "kmh": p.vehicle.kmh,
            "gear": float(p.vehicle.gear),
            "clutch": self.driver.clutch * 100.0,
            "brake": self.driver.brake * 100.0,
            "clutch_locked": float(p.vehicle.locked),
            "clutch_torque": p.vehicle.clutch_torque,
            "odometer_km": p.vehicle.odometer_m / 1000.0,
            "trip_km": p.vehicle.trip_m / 1000.0,
            "key": float({"off": 0, "acc": 1, "on": 2, "start": 3}[self.driver.key]),
            "starter": float(p.starter_engaged),
            "alt_a": p.elec.alt_a,
            "shift_refused": float(p.vehicle.last_shift_refused),
            "handbrake": float(self.driver.handbrake),
            "lights": float(self.driver.lights),
            "ac": float(self.driver.ac),
            "ambient_c": self.env.ambient_c,
            "fuel_pct": p.fuel_l / p.tank_l * 100.0,
            "mil": float(e.diag.mil),
            "epc": float(e.epc),
            "limp": float(e.limp),
            "faults_active": float(len(self.faults.active)),
            "fuel_l": p.fuel_l,
            "pedal": self.driver.pedal * 100.0,
            "map_kpa": r.map_kpa,
            "maf_gps": r.maf_gps,
            "calc_load_pct": e.calc_load * 100.0,
            "abs_load_pct": e.load_rel * 100.0,
            "ect_c": r.ect_c,
            "coolant_true_c": p.thermal.coolant_c,
            "oil_c": p.thermal.oil_c,
            "iat_c": r.iat_c,
            "thermostat": p.thermal.thermostat,
            "fan": float(e.fan),
            "lambda_wb": r.wb_lambda,
            "lambda_comb": sum(p.engine.lambda_comb) / 4.0,
            "wb_ready": float(e.wb_ready),
            "cat_c": p.exhaust.cat_c,
            "cat_est_c": e.cat_est_c,
            "egt_c": p.exhaust.egt_c,
            "vbatt": r.vbatt,
            "torque_ind": p.engine.torque_ind,
            "torque_brake": p.engine.torque_brake,
            **{f"cyl_strength_{i + 1}": p.engine.cyl_strength[i] for i in range(4)},
            **{f"cyl_misfire_{i + 1}": p.engine.misfire[i] for i in range(4)},
            "fuel_pump": float(e.act.fuel_pump),
            **self._transmission_snapshot(),
        }

    def _diesel_snapshot(self) -> dict[str, float]:
        """The diesel's values (DESIGN §17.9): boost, rail, EGR, glow plugs, DPF."""
        p, e, r = self.plant, self.ecu, self.readings
        a, ex = p.air, p.exhaust
        return {
            **self._common_snapshot(),
            "diesel": 1.0,
            "q_mg": e.q,
            "q_driver": e.q_driver,
            "q_smoke": min(e.q_smoke, 99.0),
            "q_true": sum(p.injected_mg) / 4.0,
            "soi_deg": e.soi,
            "post_mg": e.act.inj_post_mg,
            "rail_bar": r.rail_bar,
            "rail_set": e.rail_set,
            "rail_true": p.rail.bar,
            "metering_pct": e.act.rail_metering * 100.0,
            "pcv_pct": e.act.rail_pcv * 100.0,
            "boost_set": e.boost_set,
            "boost_true": a.p2 / 1000.0,
            "p3_kpa": a.p3 / 1000.0,
            "vgt_cmd": e.act.vgt_cmd * 100.0,
            "vgt_pos": a.vgt * 100.0,
            "turbo_krpm": a.turbo_rpm / 1000.0,
            "egr_cmd": e.act.egr_cmd * 100.0,
            "egr_pos": a.egr * 100.0,
            "egr_rate": a.egr_flow / max(a.egr_flow + a.air_flow, 1e-6) * 100.0,
            "maf_set": e.maf_set,
            "maf_true_gps": a.air_flow * 1000.0,
            "cyl_flow_gps": a.cyl_flow * 1000.0,
            "intake_throttle": a.throttle * 100.0,
            "charge_c": r.charge_c,
            "glow": float(e.act.glow),
            "glow_lamp": float(e.glow_lamp),
            "glow_tip_c": sum(p.glow.tip_c) / 4.0,
            "egt1_c": r.egt_c[0],
            "egt2_c": r.egt_c[1],
            "egt3_c": r.egt_c[2],
            "doc_c": ex.cat_c,
            "dpf_c": ex.dpf_c,
            "dpf_dp": r.dpf_dp_kpa,
            "dpf_dp_true": ex.dp_kpa,
            "soot_g": ex.soot_g,
            "soot_est": e.soot_est_g,
            "ash_g": ex.ash_g,
            "regen": float(e.regen_active),
            "dpf_lamp": float(e.dpf_lamp),
            **{f"balance_{i + 1}": e.balance[i] for i in range(4)},
            "fuel_temp_c": r.fuel_temp_c,
            "clatter": p.engine.clatter,
            "smoke": max(0.0, 1.45 - sum(p.engine.lambda_comb) / 4.0) if e.running else 0.0,
            "leak_gps": a.leak_flow * 1000.0,
            "knock_int": 0.0,
            "exh_leak": 0.0,
            # petrol channels some views expect
            "rpm_target": e.air.target_rpm,
            "throttle_pct": a.throttle * 100.0,
            "tps_a_pct": r.tps_a_pct,
        }

    HCM_MODES = ("off", "ready", "ev", "starting", "hybrid", "charge", "regen")

    def _hybrid_snapshot(self) -> dict[str, float]:
        """Hybrid values (DESIGN §18.8): motors, battery, power flow, modes. Empty on the other cars."""
        h, b = self.hcm, self.bms
        if h is None:
            return {}
        p = self.plant
        bat = p.battery
        return {
            "hybrid": 1.0,
            "plug_in": float(p.hybrid.plug_in),
            "ready": float(h.ready),
            "hcm_mode": float(self.HCM_MODES.index(h.mode)) if h.mode in self.HCM_MODES else 0.0,
            "engine_req": float(h.engine_on),
            "engine_target_rpm": h.n_target,
            "engine_torque_req": h.t_e_req,
            "wheel_nm": h.wheel_nm,
            "regen_nm": h.regen_nm,
            "power_kw": h.p_wheel / 1000.0,
            # the cluster's power meter: driving power in % of the system's, regeneration in % of MG2's
            "power_pct": 100.0 * (h.p_wheel / (h.cal.system_kw * 1000.0) if h.p_wheel >= 0.0
                                  else h.p_wheel / (p.hybrid.mg2_power_kw * 1000.0)),
            "mg1_rpm": p.mg1.rpm,
            "mg2_rpm": p.mg2.rpm,
            "mg1_nm": p.mg1.torque,
            "mg2_nm": p.mg2.torque,
            "mg1_kw": p.mg1.elec_w / 1000.0,
            "mg2_kw": p.mg2.elec_w / 1000.0,
            "soc": b.soc * 100.0,
            "soc_true": bat.soc * 100.0,
            "batt_v": bat.terminal_v,
            "batt_a": bat.current,
            "batt_kw": bat.power_w / 1000.0,
            "batt_temp": b.temp_c,
            "batt_temp_true": bat.temp_c,
            "p_dis_max": b.p_dis_max / 1000.0,
            "p_chg_max": b.p_chg_max / 1000.0,
            "friction_share": p.ecvt.friction_share * 100.0,
            "inverter_c": p.inverter_temp_c,
            "dcdc_a": p.elec.alt_a if h.ready else 0.0,
            "charge_depleting": float(h.charge_depleting),
            "ev_button": float(h.ev_button),
            "hyb_selector": float("PRNDB".index(self.driver.selector)) if self.driver.selector in "PRNDB" else 0.0,
            "selector_refused": float(self.t - self.selector_refused_t < 1.5),
            "ready_refused": {"": 0.0, "brake": 1.0, "plugged": 2.0, "hybrid": 3.0}.get(h.refused, 0.0),
            "hybrid_fault": float(bool(h.dtc.pending or h.dtc.confirmed or b.dtc.pending or b.dtc.confirmed)),
            "plugged": float(p.plug_state() != "none"),
            "charging": float(p.charge_w > 0.0),
            "charge_kw": p.charge_w / 1000.0,
            "inspection": float(self.ecu.inspection),
            "ev_km": h.ev_km_since_engine,
        }

    SELECTORS = "PRNDM"

    def _transmission_snapshot(self) -> dict[str, float]:
        """Automatic gearbox values (zeros with the manual). Numbers only: snapshots are exported as CSV."""
        box, t = self.plant.vehicle.auto, self.tcm
        if box is None or t is None:
            return {"automatic": 0.0}
        return {
            "automatic": 1.0,
            "selector_refused": float(self.t - self.selector_refused_t < 1.5),
            "selector": float(self.SELECTORS.index(self.driver.selector)) if self.driver.selector in self.SELECTORS
            else 0.0,
            "tcm_gear": float(t.gear),
            "box_gear": float(box.gear),
            "tss_rpm": box.turbine_rpm,
            "oss_rpm": box.output_rpm(self.plant.vehicle),
            "tcc_slip": self.plant.engine.rpm - box.turbine_rpm,
            "tcc_cmd": t.tcc * 100.0,
            "tcc_locked": float(box.tcc_locked),
            "tft": box.tft_c,
            "tft_read": t.tft_c,
            "line_kpa": box.line_kpa,
            "shifting": float(box.shifting),
            "torque_red": t.torque_reduction * 100.0,
            "tcm_limp": float(t.limp),
            "tcm_mil": float(t.mil),
            "gear_ratio_meas": t.ratio_measured,
            "trailer_kg": self.plant.vehicle.trailer_kg,
        }
