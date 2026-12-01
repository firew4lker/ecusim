# SPDX-License-Identifier: GPL-3.0-or-later
"""6-speed automatic gearbox with a torque converter (DESIGN §15.2, §15.3, §15.6).

Three rotating bodies: the engine (pump), the converter turbine with the gearbox input, and the vehicle
(referred to the turbine through the gear ratio). Two friction joints link them:

- the converter lock-up clutch (TCC) between engine and turbine, in parallel with the fluid coupling;
- the applied gear clutch between turbine and output.

Each joint is either locked (the bodies turn together while the torque it must carry stays within its
capacity) or slipping (it carries its capacity, in the direction that reduces the slip), like the manual
clutch in ``vehicle.py``. The fluid coupling itself is a smooth torque law and is integrated explicitly.

The TCM commands the gear, the shift time and the TCC capacity; faults act on the hardware here (a
slipping clutch, a stuck TCC, a stuck shift solenoid, low fluid) and the TCM has to notice them.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from ..core.tables import clamp

STATIC_BRAKE_FACTOR = 2.4  # stopped: the pads hold well beyond the braking force (a diesel's stall test)

AUTO_RATIOS = {1: 4.148, 2: 2.370, 3: 1.556, 4: 1.155, 5: 0.859, 6: 0.686}
AUTO_REVERSE = 3.394
AUTO_FINAL_DRIVE = 3.75
RPM_PER_RADS = 60.0 / (2.0 * math.pi)

K_STALL = 200.0  # converter capacity factor at stall, rpm / sqrt(Nm): stall ~2400 rpm at ~145 Nm
K_OVERRUN = 260.0  # when the wheels drive the engine (coasting)
SR_COUPLING = 0.85  # speed ratio where torque multiplication ends
TR_STALL = 2.0
J_TURBINE = 0.06  # turbine, input shaft and clutch drums, kg m²
GEAR_CLUTCH_NM = 450.0  # turbine-side capacity of a fully applied gear clutch (~1.5x the most the turbine delivers)
TCC_MAX_NM = 450.0
ENGAGE_S = 0.35  # N -> D/R: the clutch fills and ramps
FLUID_HEAT_J_K = 20000.0
FLUID_COOL_W_K = 80.0  # cooler in the radiator tank, to the coolant
FLUID_AIR_W_K_PER_MS = 1.0  # extra cooling with road speed (case and pan)


def converter_torques(n_p: float, n_t: float, k_stall: float = K_STALL) -> tuple[float, float]:
    """(pump torque, turbine torque) in Nm for pump and turbine speeds in rpm.

    Pump torque loads the engine; turbine torque drives the gearbox. When the turbine outruns the pump
    (coasting) both are negative: the wheels drive the engine through the fluid."""
    if n_p >= n_t:
        if n_p < 1.0:
            return 0.0, 0.0
        sr = max(0.0, n_t) / n_p
        cap = 1.0 if sr < 0.6 else max(0.0, (1.0 - sr) / 0.4) ** 0.6
        tr = TR_STALL - (TR_STALL - 1.0) * sr / SR_COUPLING if sr < SR_COUPLING else 1.0
        t_p = (n_p / k_stall) ** 2 * cap
        return t_p, tr * t_p
    if n_t < 1.0:
        return 0.0, 0.0
    sr = max(0.0, n_p) / n_t
    cap = 1.0 if sr < 0.6 else max(0.0, (1.0 - sr) / 0.4) ** 0.6
    t = -((n_t / K_OVERRUN) ** 2) * cap
    return t, t


@dataclass
class TcmCommand:
    """What the TCM drives (shift solenoids, line pressure, TCC) expressed as what the hardware should do."""

    gear: int = 0  # -1 R, 0 N (or P), 1..6
    park: bool = True
    shift_s: float = 0.4  # inertia-phase duration for the next shift
    tcc: float = 0.0  # lock-up clutch capacity 0..1
    line_kpa: float = 0.0


class AutomaticGearbox:
    def __init__(self, k_stall: float = K_STALL, gear_clutch_nm: float = GEAR_CLUTCH_NM) -> None:
        self.k_stall = k_stall  # converter matched to the engine (DESIGN §16.4)
        self.gear_clutch_nm = gear_clutch_nm
        self.gear = 0
        self.ratio = 0.0  # gearbox ratio now (negative in reverse); ramps during a shift
        self.omega_t = 0.0
        self.engage = 0.0  # gear clutch apply after N -> D/R, 0..1
        self.shifting = False
        self._shift_from = 0.0
        self._shift_to = 0.0
        self._shift_t = 0.0
        self._shift_dur = 0.4
        self.tcc_locked = False
        self.gear_locked = False
        self.park = True
        self.tft_c = 15.0
        self.line_kpa = 0.0
        self.cmd = TcmCommand()
        # outputs for sensors / UI
        self.t_pump = 0.0
        self.t_turbine = 0.0
        self.tcc_torque = 0.0
        self.gear_torque = 0.0
        self.loss_w = 0.0
        # Fault hooks
        self.slip_gear: int | None = None  # this gear's clutch slips
        self.slip_severity = 0.0  # 0..1: capacity lost
        self.tcc_stuck: str | None = None  # "off" | "on"
        self.stuck_gear: int | None = None  # shift solenoid stuck: the hardware stays in this gear
        self.low_fluid = 0.0  # 0..1: all clutches lose capacity, more heat

    # ------------------------------------------------------------------ helpers
    @staticmethod
    def gear_ratio(gear: int) -> float:
        if gear == -1:
            return -AUTO_REVERSE
        return AUTO_RATIOS.get(gear, 0.0)

    def soak(self, temp_c: float) -> None:
        self.tft_c = temp_c

    @property
    def total_ratio(self) -> float:
        return self.ratio * AUTO_FINAL_DRIVE

    def _clutch_capacity(self) -> float:
        if self.gear == 0:
            return 0.0
        cap = self.gear_clutch_nm * self.engage * max(0.08, 1.0 - 1.5 * self.low_fluid)  # starved pump, aerated fluid
        if self.slip_gear is not None and self.gear == self.slip_gear:
            cap *= max(0.03, 1.0 - self.slip_severity)
        # line pressure follows the TCM's command; with no pressure (engine stopped) nothing is applied
        return cap * clamp(self.line_kpa / 350.0, 0.0, 1.0)

    def _tcc_capacity(self) -> float:
        if self.tcc_stuck == "on":
            return TCC_MAX_NM
        if self.tcc_stuck == "off":
            return 0.0
        return TCC_MAX_NM * clamp(self.cmd.tcc, 0.0, 1.0) * (1.0 - 0.5 * self.low_fluid)

    # ------------------------------------------------------------------ TCM interface
    def command(self, cmd: TcmCommand, engine_rpm: float) -> None:
        self.cmd = cmd
        self.park = cmd.park
        # line pressure from the engine-driven pump
        self.line_kpa = (cmd.line_kpa if engine_rpm > 250.0 else 0.0) * (1.0 - 0.4 * self.low_fluid)
        target = cmd.gear
        if self.stuck_gear is not None and target > 0:
            target = self.stuck_gear  # a stuck shift valve holds the hardware in one gear
        if target == self.gear:
            return
        if target == 0 or self.gear == 0 or (target < 0) != (self.gear < 0):
            # engagement from neutral, or into neutral / reverse: the clutches release and refill
            self.gear = target
            self.ratio = self.gear_ratio(target)
            self.engage = 0.0
            self.gear_locked = False
            self.shifting = False
            return
        # forward-to-forward shift: the ratio moves over the inertia phase
        self._shift_from = self.ratio
        self._shift_to = self.gear_ratio(target)
        self._shift_t = 0.0
        dur = cmd.shift_s
        if self.slip_gear is not None and target == self.slip_gear:
            dur *= 1.0 + 5.0 * self.slip_severity  # the off-going clutch hands over to one that cannot grip
        self._shift_dur = dur * (1.0 + 1.5 * self.low_fluid)
        self.gear = target
        self.shifting = True

    # ------------------------------------------------------------------ dynamics
    def step(self, dt: float, veh, eng, f_brake: float) -> None:
        """Advance engine, turbine and vehicle by ``dt`` (``veh`` is the Vehicle, ``eng`` the EngineCore)."""
        if self.shifting:
            self._shift_t += dt
            x = clamp(self._shift_t / max(self._shift_dur, 1e-3), 0.0, 1.0)
            self.ratio = self._shift_from + (self._shift_to - self._shift_from) * x
            if x >= 1.0:
                self.shifting = False
        if self.gear != 0 and self.engage < 1.0:
            self.engage = min(1.0, self.engage + dt / ENGAGE_S)

        r = veh.spec.wheel_radius_m
        j_e = eng.spec.inertia_kgm2
        t_e = eng.torque_net
        w_e = eng.omega
        w_t = self.omega_t
        n_p, n_t = w_e * RPM_PER_RADS, w_t * RPM_PER_RADS
        t_p, t_t = converter_torques(n_p, n_t, self.k_stall)
        self.t_pump, self.t_turbine = t_p, t_t
        c_tcc = self._tcc_capacity()
        if self.shifting and self.tcc_stuck != "on":
            c_tcc = 0.0  # the TCM releases the lock-up clutch for every shift
        c_g = self._clutch_capacity()
        rt = self.total_ratio
        parked = self.park and abs(veh.v) < 1.4

        # ---- vehicle side referred to the turbine
        coupled = rt != 0.0 and c_g > 0.0 and not parked
        if coupled:
            m_eff = veh.mass_total * veh.spec.rotating_mass_factor
            j_v = m_eff * r * r / (rt * rt)
            w_v = veh.v / r * rt
            f_res = veh._resist_force(veh.v)
            if abs(veh.v) > 0.02:
                f_res += math.copysign(f_brake, veh.v)
            t_road = f_res * r / rt
        else:
            j_v, w_v, t_road = 0.0, 0.0, 0.0
            self.gear_locked = False

        # standing still with the brakes holding: the vehicle is ground (the turbine stalls against it)
        held = coupled and abs(veh.v) <= 0.02 and f_brake > 0.0
        if held:
            static = STATIC_BRAKE_FACTOR * f_brake + veh.spec.crr * veh.mass_total * 9.81
            drive_force = abs(self.gear_torque) * abs(rt) / r if self.gear_locked else c_g * abs(rt) / r
            if abs(t_t) * abs(rt) / r > static and drive_force > static:
                held = False

        # ---- joint torques: locked joints carry what they must (within capacity), slipping ones their capacity
        def friction(cap: float, slip: float) -> float:
            return math.copysign(cap, slip) if abs(slip) > 1e-6 else 0.0

        if self.tcc_locked and c_tcc <= 0.0:
            self.tcc_locked = False
        if self.gear_locked and not coupled:
            self.gear_locked = False

        for _ in range(3):  # unlock joints whose required torque exceeds their capacity, then settle
            changed = False
            if held:
                # vehicle fixed: turbine fixed by the locked gear clutch, or free behind a slipping one
                if self.gear_locked and self.tcc_locked and abs(t_e - t_p) > c_tcc:
                    # engine tied to a stopped turbine: the TCC slips if it can (else the engine stalls)
                    self.tcc_locked = False
                break
            if self.tcc_locked and self.gear_locked:
                j = j_e + J_TURBINE + j_v
                a = (t_e - t_road) / j
                need_tcc = t_e - j_e * a
                need_g = t_road + j_v * a
                if abs(need_tcc) > c_tcc:
                    self.tcc_locked = False
                    changed = True
                if abs(need_g) > c_g:
                    self.gear_locked = False
                    changed = True
            elif self.tcc_locked:
                f_g = friction(c_g, w_t - w_v) if coupled else 0.0
                a = (t_e - f_g) / (j_e + J_TURBINE)
                if abs(t_e - j_e * a) > c_tcc:
                    self.tcc_locked = False
                    changed = True
            elif self.gear_locked:
                f_tcc = friction(c_tcc, w_e - w_t)
                a = (t_t + f_tcc - t_road) / (J_TURBINE + j_v)
                if abs(t_road + j_v * a) > c_g:
                    self.gear_locked = False
                    changed = True
            if not changed:
                break

        # ---- integrate
        f_tcc = 0.0 if self.tcc_locked else friction(c_tcc, w_e - w_t)
        f_g = 0.0 if (self.gear_locked or not coupled) else friction(c_g, w_t - w_v)
        if held and self.gear_locked:
            # turbine stopped against the held vehicle
            if self.tcc_locked:
                new_e = 0.0  # a locked converter on a stopped car stalls the engine
                f_tcc = t_e
            else:
                new_e = w_e + (t_e - t_p - f_tcc) / j_e * dt
            self.tcc_torque = f_tcc
            self.gear_torque = t_t + f_tcc
            eng.set_speed(max(0.0, new_e), dt)
            self.omega_t = 0.0
            veh.v = 0.0
            self._heat(dt, n_p, 0.0, t_p, t_t, f_tcc, w_e, 0.0, 0.0, veh)
            return

        if self.tcc_locked and self.gear_locked:
            # everything turns together; the vehicle speed is the continuous quantity (the ratio may move)
            j = j_e + J_TURBINE + j_v
            a = (t_e - t_road) / j
            w = w_v + a * dt
            self.tcc_torque = t_e - j_e * a
            self.gear_torque = t_road + j_v * a
            veh.v = w / rt * r
            w = max(0.0, w) if rt > 0 else w
            eng.set_speed(max(0.0, w), dt)
            self.omega_t = w
            self._heat(dt, n_p, n_t, 0.0, 0.0, 0.0, w, w, w, veh)
            return
        if self.tcc_locked:
            a = (t_e - f_g) / (j_e + J_TURBINE)
            new_e = w_e + a * dt
            new_t = new_e
            self.tcc_torque = t_e - j_e * a
        else:
            new_e = w_e + (t_e - t_p - f_tcc) / j_e * dt
            if self.gear_locked:
                # turbine tied to the vehicle: integrate from the vehicle's speed at the current ratio
                new_t = w_v + (t_t + f_tcc - t_road) / (J_TURBINE + j_v) * dt
            else:
                new_t = w_t + (t_t + f_tcc - f_g) / J_TURBINE * dt
            self.tcc_torque = f_tcc
        eng.set_speed(max(0.0, new_e), dt)
        new_e = eng.omega

        if self.gear_locked:
            self.gear_torque = t_road + j_v * ((new_t - w_v) / dt)
            veh.v = new_t / rt * r
        else:
            self.gear_torque = f_g
            drive = f_g * rt / r if coupled else 0.0
            if parked:
                veh.v = 0.0
            else:
                veh._advance_vehicle(dt, drive, f_brake)
            new_w_v = veh.v / r * rt if rt != 0.0 else 0.0
            # gear clutch grabs when the slip crosses zero and it can carry the load
            if coupled and ((w_t - w_v) * (new_t - new_w_v) <= 0.0 or abs(new_t - new_w_v) < 0.5):
                j_tv = J_TURBINE + j_v
                w_lock = (J_TURBINE * new_t + j_v * new_w_v) / j_tv if j_tv > 0 else new_t
                if abs(t_road) <= c_g:
                    self.gear_locked = True
                    new_t = w_lock
                    veh.v = w_lock / rt * r
        if self.shifting and self.gear_locked:
            new_t = veh.v / r * rt  # the ratio ramp drags the turbine to the new gear's speed
        # lock-up clutch grabs when engine and turbine meet and it can carry the torque
        if not self.tcc_locked and c_tcc > 0.0:
            if (w_e - w_t) * (new_e - new_t) <= 0.0 or abs(new_e - new_t) < 1.0:
                if abs(t_e) <= c_tcc:
                    self.tcc_locked = True
                    w = (j_e * new_e + J_TURBINE * new_t) / (j_e + J_TURBINE)
                    eng.set_speed(max(0.0, w), 0.0)
                    new_t = w
        self.omega_t = new_t
        self._heat(dt, n_p, n_t, t_p, t_t, self.tcc_torque, new_e, new_t, veh.v / r * rt if rt else 0.0, veh)

    def _heat(self, dt, n_p, n_t, t_p, t_t, f_tcc, w_e, w_t, w_v, veh) -> None:
        loss = abs(t_p * w_e - t_t * w_t)  # converter: pump power in minus turbine power out
        loss += abs(f_tcc * (w_e - w_t))
        if not self.gear_locked and self.gear != 0:
            loss += abs(self.gear_torque * (w_t - w_v))
        loss += 250.0 if w_e > 10.0 else 0.0  # pump and churning
        loss *= 1.0 + 0.6 * self.low_fluid
        self.loss_w = loss
        cool = FLUID_COOL_W_K * (self.tft_c - veh.coolant_c) + FLUID_AIR_W_K_PER_MS * abs(veh.v) * (
            self.tft_c - veh.ambient_c)
        self.tft_c += (loss - cool) / FLUID_HEAT_J_K * dt

    # ------------------------------------------------------------------ observation
    @property
    def turbine_rpm(self) -> float:
        return self.omega_t * RPM_PER_RADS

    def output_rpm(self, veh) -> float:
        """Gearbox output shaft speed (before the final drive)."""
        return veh.v / veh.spec.wheel_radius_m * AUTO_FINAL_DRIVE * RPM_PER_RADS
