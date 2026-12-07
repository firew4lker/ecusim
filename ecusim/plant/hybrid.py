# SPDX-License-Identifier: GPL-3.0-or-later
"""Power-split hybrid (true state): eCVT driveline, motor-generators, high-voltage battery, DC-DC converter,
charger (DESIGN §18.3). Built on the petrol plant: intake, fuel, combustion, exhaust and cooling are the same;
the driveline and the 12 V supply are replaced."""

from __future__ import annotations

import math
import random

from ..calib.engine import EngineSpec
from ..calib.hybrid import CELL_OCV, HybridSpec
from ..core.signals import Actuators, DriverInputs, Environment, HybridCommand
from ..core.tables import clamp
from . import Plant
from .automatic import STATIC_BRAKE_FACTOR
from .engine import RPM_PER_RADS


class MotorGenerator:
    """A permanent-magnet motor-generator and its inverter: torque limited by speed, losses, temperature."""

    def __init__(self, name: str, torque_nm: float, power_kw: float, max_rpm: float, inertia: float, eff: float,
                 ambient_c: float):
        self.name = name
        self.torque_max = torque_nm
        self.power_max = power_kw * 1000.0
        self.max_rpm = max_rpm
        self.inertia = inertia
        self.eff = eff
        self.torque = 0.0
        self.omega = 0.0
        self.temp_c = ambient_c
        # Fault hooks
        self.resolver_failed = False
        self.derate = 1.0  # cooling failure / over-temperature

    @property
    def rpm(self) -> float:
        return self.omega * RPM_PER_RADS

    def limit(self, omega: float) -> float:
        """Torque available at this speed (constant torque, then constant power)."""
        over = abs(omega * RPM_PER_RADS) / self.max_rpm
        if over > 1.1:
            return 0.0
        if over > 1.0:
            return self.torque_max * 0.3 * (1.1 - over) / 0.1 * self.derate  # fading just above rated speed
        t = self.torque_max if abs(omega) < 1.0 else min(self.torque_max, self.power_max / abs(omega))
        return t * self.derate

    def apply(self, cmd_nm: float, omega: float) -> float:
        t = self.limit(omega)
        self.torque = clamp(cmd_nm, -t, t)
        self.omega = omega
        return self.torque

    @property
    def elec_w(self) -> float:
        """Electrical power drawn from the bus (+) or delivered to it (-)."""
        p = self.torque * self.omega
        return p / self.eff if p > 0.0 else p * self.eff

    def heat(self, dt: float, coolant_c: float) -> None:
        loss = abs(self.torque * self.omega) * (1.0 - self.eff) + 30.0 * (self.torque / max(self.torque_max, 1.0)) ** 2
        self.temp_c += dt * (loss - 25.0 * (self.temp_c - coolant_c)) / 4000.0


class HvBattery:
    """Lithium-ion pack: cells in series in modules, open-circuit voltage by state of charge, internal resistance by
    temperature and age, a thermal mass cooled by a fan (or a liquid loop on the plug-in)."""

    def __init__(self, spec: HybridSpec, ambient_c: float):
        self.spec = spec
        self.soc = spec.soc_initial
        self.temp_c = ambient_c
        n = spec.modules
        self.module_soc_offset = [0.0] * n  # fault: a module drifting from the others
        self.module_r_factor = [1.0] * n  # fault: an aged module (more resistance)
        self.module_capacity = [1.0] * n  # fault: an aged module (less capacity)
        self.current = 0.0
        self.terminal_v = 0.0
        self.power_w = 0.0
        self.contactors = False
        # Fault hooks
        self.insulation_kohm = 5000.0  # to the body; low = isolation fault
        self.hvil_open = False
        self.fan_failed = False
        self.temp_offset = [0.0, 0.0, 0.0]  # sensors
        self.age = 0.0  # 0..1 whole-pack ageing

    def cell_r(self) -> float:
        s = self.spec
        cold = math.exp(max(0.0, 25.0 - self.temp_c) / 22.0)
        return s.cell_r_ohm * cold * (1.0 + 1.5 * self.age)

    def module_ocv(self, i: int) -> float:
        cells = self.spec.cells / self.spec.modules
        return cells * CELL_OCV(clamp(self.soc + self.module_soc_offset[i], 0.0, 1.0))

    def ocv(self) -> float:
        return sum(self.module_ocv(i) for i in range(self.spec.modules))

    def resistance(self) -> float:
        cells = self.spec.cells / self.spec.modules
        return sum(cells * self.cell_r() * self.module_r_factor[i] for i in range(self.spec.modules))

    def module_v(self, i: int) -> float:
        cells = self.spec.cells / self.spec.modules
        return self.module_ocv(i) - self.current * cells * self.cell_r() * self.module_r_factor[i]

    def step(self, dt: float, power_w: float, fan: float, air_c: float) -> None:
        s = self.spec
        ocv, r = self.ocv(), self.resistance()
        if not self.contactors:
            power_w = 0.0
        # P = (OCV - I R) I  ->  I = (OCV - sqrt(OCV² - 4 R P)) / 2R; beyond the maximum the voltage collapses
        disc = ocv * ocv - 4.0 * r * power_w
        i = (ocv - math.sqrt(max(disc, 0.0))) / (2.0 * r) if r > 0.0 else power_w / max(ocv, 1.0)
        self.current = i
        self.power_w = power_w
        self.terminal_v = ocv - i * r if self.contactors else 0.0
        weakest = min(self.module_capacity)
        self.soc = clamp(self.soc - i * dt / (3600.0 * s.cell_ah * (1.0 - 0.3 * self.age) * weakest), 0.0, 1.0)
        heat = i * i * r
        ua = s.batt_ua_w_k + (0.0 if self.fan_failed else s.batt_fan_ua_w_k * clamp(fan, 0.0, 1.0))
        self.temp_c += dt * (heat - ua * (self.temp_c - air_c)) / s.batt_heat_j_k


class Ecvt:
    """Planetary power split: the engine on the carrier, MG1 on the sun, the ring driving the wheels (and MG2
    through its reduction). Two degrees of freedom: engine speed and road speed; MG1 sets the ratio."""

    def __init__(self, spec: HybridSpec):
        self.spec = spec
        self.mg1: MotorGenerator | None = None
        self.mg2: MotorGenerator | None = None
        self.park = True
        self.friction_share = 1.0
        self.ring_torque = 0.0  # from the planetary gear (the engine path), Nm at the ring
        self.engine_held = True  # engine at rest (its friction, or the one-way clutch, holds the carrier)

    def ring_omega(self, veh) -> float:
        return veh.v / veh.spec.wheel_radius_m * self.spec.ring_to_wheel

    def step(self, dt: float, veh, eng, f_brake: float) -> None:
        s = self.spec
        S, R = float(s.sun_teeth), float(s.ring_teeth)
        k = (S + R) / S
        mg1, mg2 = self.mg1, self.mg2
        w_r = self.ring_omega(veh)
        w_e = eng.omega
        j_eff = eng.spec.inertia_kgm2 + mg1.inertia * k * k
        t1 = mg1.torque
        t_e = eng.torque_net
        # engine (carrier) acceleration; the sun's tooth force passes MG1's torque to the ring
        a_e = (t_e + t1 * k) / j_eff
        held = w_e <= 0.5 and a_e < 0.0 and (t_e <= 0.0 or not eng.fuel_burned)
        if held:
            # the engine does not turn backwards: its compression and friction (or the one-way clutch) hold it,
            # and the carrier becomes a fixed point: MG1 then drives the ring directly
            self.engine_held = True
            eng.set_speed(0.0, dt)
            f = -t1 / S
        else:
            self.engine_held = False
            eng.set_speed(max(0.0, w_e + a_e * dt), dt)
            f = (mg1.inertia * k * a_e - t1) / S
        self.ring_torque = f * R
        t_ring = self.ring_torque + mg2.torque * s.mg2_reduction
        r = veh.spec.wheel_radius_m
        f_drive = t_ring * s.ring_to_wheel / r
        f_fric = f_brake * self.friction_share
        if self.park and abs(veh.v) < 1.4:
            veh.v = 0.0  # parking pawl
        else:
            veh._advance_vehicle(dt, f_drive, f_fric)
        # held still by the brakes: the regenerative share cannot hold a stopped car, the friction brakes do
        if abs(veh.v) < 0.02 and f_brake > 0.0:
            static = STATIC_BRAKE_FACTOR * f_brake + veh.spec.crr * veh.mass_total * 9.81
            if abs(f_drive) <= static:
                veh.v = 0.0
        w_r = self.ring_omega(veh)
        mg2.omega = w_r * s.mg2_reduction
        mg1.omega = (k * eng.omega - (R / S) * w_r)
        d = abs(veh.v) * dt
        veh.odometer_m += d
        veh.trip_m += d


class HybridPlant(Plant):
    """The hybrid car: the petrol plant's engine, intake, exhaust and cooling, with the eCVT, the motors, the HV
    battery and the DC-DC converter. ``cmd`` (set by the simulator each step) carries what the HCM and BMS
    command."""

    family = "hybrid"

    def __init__(self, env: Environment, rng: random.Random, dt: float, spec: EngineSpec | None = None,
                 hybrid: HybridSpec | None = None):
        super().__init__(env, rng, dt, spec)
        self.hybrid = h = hybrid or HybridSpec()
        self.mg1 = MotorGenerator("MG1", h.mg1_torque_nm, h.mg1_power_kw, h.mg1_max_rpm, h.mg1_inertia, h.motor_eff,
                                  env.ambient_c)
        self.mg2 = MotorGenerator("MG2", h.mg2_torque_nm, h.mg2_power_kw, h.mg2_max_rpm, h.mg2_inertia, h.motor_eff,
                                  env.ambient_c)
        self.battery = HvBattery(h, env.ambient_c)
        self.ecvt = Ecvt(h)
        self.ecvt.mg1, self.ecvt.mg2 = self.mg1, self.mg2
        self.vehicle.ecvt = self.ecvt
        self.cmd = HybridCommand()
        self.inverter_temp_c = env.ambient_c
        self.aux_w = 0.0
        self.dcdc_w = 0.0
        self.bus_v = 0.0  # HV bus after the contactors
        self.plug_connected = False  # plug-in: the charging cable is in the port (Environment)
        self.charger_kw = 3.3  # wallbox / cable rating: 3.3 or 6.6 kW
        self.charge_w = 0.0
        # Fault hooks
        self.inverter_pump_failed = False
        self.dcdc_failed = False
        self.charger_failed = False
        self.pilot_fault = False  # the charge point's pilot signal is missing or wrong
        self.starter_interlock = False

    def plug_state(self) -> str:
        """The pilot signal as the charger sees it (IEC 61851 / J1772 states, simplified)."""
        if not (self.hybrid.plug_in and self.plug_connected):
            return "none"
        if self.pilot_fault:
            return "no_pilot"  # the plug is in (proximity contact) but the charge point's pilot is missing
        return "charging" if self.charge_w > 0.0 else "connected"

    def soak(self, temp_c: float) -> None:
        super().soak(temp_c)
        if hasattr(self, "battery"):
            self.battery.temp_c = temp_c
            self.inverter_temp_c = temp_c
            self.mg1.temp_c = self.mg2.temp_c = temp_c

    # ----------------------------------------------------------------- driveline
    def _drive(self, dt: float, act: Actuators, drv: DriverInputs, spark: float) -> None:
        th = self.thermal
        eng = self.engine
        key_on = drv.ecu_powered
        veh = self.vehicle
        veh.coolant_c, veh.ambient_c = th.coolant_c, self.env.ambient_c
        cmd = self.cmd
        bat = self.battery
        bat.contactors = cmd.contactors  # closed when READY, or for charging with the car off
        live = bat.contactors and key_on
        self.ecvt.park = cmd.park
        self.ecvt.friction_share = cmd.friction_share if live else 1.0
        self.starter_engaged = False
        # motors only work with the HV bus up (and a working resolver: the inverter needs the rotor position)
        self.mg1.apply(cmd.mg1_nm if live and not self.mg1.resolver_failed else 0.0, self.mg1.omega)
        self.mg2.apply(cmd.mg2_nm if live and not self.mg2.resolver_failed else 0.0, self.mg2.omega)
        eng.step(dt, self.air.cyl_flow, self.fuel.arriving, self.vap, spark, self.mbt, th.coolant_c, th.oil_c,
                 self.air.map_pa, self.exhaust.p_exh_pa, False, self.elec.bus_v, 1.0, 0.0, key_on, integrate=False)
        veh.step(dt, eng, 0.0, drv.brake, drv.handbrake)

    # ----------------------------------------------------------------- electrics
    def _electrical(self, dt: float, act: Actuators, drv: DriverInputs) -> None:
        cmd = self.cmd
        bat = self.battery
        key_on = drv.ecu_powered
        # 12 V: the DC-DC converter takes the alternator's place (shown to the 12 V model as a running alternator)
        dcdc_on = cmd.dcdc and bat.contactors and not self.dcdc_failed
        self.elec.step(dt, key_on, False, 2000.0 if dcdc_on else 0.0, 0.0, 0.0, act.fan if key_on else 0,
                       act.wb_heater and key_on, act.nb_heater and key_on, drv.lights)
        self.dcdc_w = self.elec.alt_a * self.elec.bus_v / self.hybrid.dcdc_eff if dcdc_on else 0.0
        self.aux_w = (1500.0 if drv.ac and bat.contactors else 0.0)  # electric A/C compressor
        # plug-in charging (an AC charger feeding the pack)
        ok = self.hybrid.plug_in and self.plug_connected and not self.charger_failed and not self.pilot_fault
        self.charge_w = min(cmd.charge_w, self.charger_kw * 1000.0) * self.hybrid.charger_eff if ok else 0.0
        p = self.mg1.elec_w + self.mg2.elec_w + self.dcdc_w + self.aux_w - self.charge_w
        air = self.env.ambient_c + 0.3 * (self.thermal.underhood_c - self.env.ambient_c)
        bat.step(dt, p, cmd.batt_fan, air)
        self.bus_v = bat.terminal_v
        # motor / inverter cooling loop
        cool = self.env.ambient_c + 10.0 if not self.inverter_pump_failed else self.inverter_temp_c
        for m in (self.mg1, self.mg2):
            m.heat(dt, cool)
        live = bat.contactors
        loss = (0.04 * (abs(self.mg1.elec_w) + abs(self.mg2.elec_w)) + 150.0) if live else 0.0
        ua = 8.0 if self.inverter_pump_failed else 60.0  # coolant flow; without it only the housing sheds heat
        self.inverter_temp_c += dt * (loss - ua * (self.inverter_temp_c - self.env.ambient_c)) / 4000.0
        hot = max(self.inverter_temp_c, self.mg1.temp_c, self.mg2.temp_c)
        derate = clamp((150.0 - hot) / 30.0, 0.2, 1.0)
        self.mg1.derate = self.mg2.derate = derate
