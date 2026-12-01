# SPDX-License-Identifier: GPL-3.0-or-later
"""Diesel readiness monitors (DESIGN §17.6): the compression-ignition set.

PID 01 byte C/D bits for a diesel: 0 NMHC catalyst, 1 NOx/SCR, 3 boost pressure, 5 exhaust gas sensor,
6 PM filter, 7 EGR/VVT. Continuous: misfire (at idle), fuel system (rail pressure), comprehensive components.
"""

from __future__ import annotations

import math
from typing import TYPE_CHECKING

from ...core.tables import clamp
from ..diag.mode06 import UAS_COUNTS, UAS_MS, UAS_PCT, UAS_PCT_SIGNED
from ..diag.monitors import ComponentsMonitor, MisfireMonitor, Monitor, UnsupportedMonitor, _mk

if TYPE_CHECKING:
    from ..diag.diagnostics import Diagnostics

BALANCE_CODES = ("P0263", "P0266", "P0269", "P0272")


# ====================================================================== continuous
class DieselMisfireMonitor(MisfireMonitor):
    """OBD asks diesels to detect misfire at idle (a missing firing is easy to see on a smooth idle)."""

    def step(self, diag: "Diagnostics", dt: float) -> None:
        e, r = diag.ecm, diag.readings
        idle = e.mode == "run" and e.air.idle_active and r.vss_kmh < 2.0 and e.t_run > 5.0 and r.rpm < 1300.0
        if not idle:
            self._last_counts = None
            self.hint = "evaluated at idle"
            self.cat_damage = False
            return
        super().step(diag, dt)
        self.cat_damage = False  # no catalyst to protect: the MIL does not flash


class DieselFuelSystemMonitor(Monitor):
    """Rail pressure control (P0087 / P0088 / P0093) and cylinder balance limits (P0263...)."""

    key = "fuel"
    name = "Fuel system"
    continuous = True
    bit = 1

    def __init__(self) -> None:
        super().__init__()
        self._low = self._high = self._ok = self._leak = 0.0
        self._bal = [0.0] * 4
        self._p_prev: float | None = None
        self._decay = 0.0
        self._decay_t = 0.0
        self._decay_done = False

    def declare(self, diag: "Diagnostics") -> None:
        diag.mode06.declare(0x81, [(0x80, UAS_PCT_SIGNED, -2000, 2000), (0x81, UAS_COUNTS, 0, 700)])

    def new_cycle(self) -> None:
        super().new_cycle()
        self._low = self._high = self._ok = self._leak = 0.0
        self._bal = [0.0] * 4

    def step(self, diag: "Diagnostics", dt: float) -> None:
        e, r = diag.ecm, diag.readings
        c = e.cal
        if e.mode != "run" or e.t_run < 2.0 or e.inputs.rail_failed:
            self.hint = "needs the engine running with a working rail sensor"
            return
        self.enabled_this_cycle = True
        err = r.rail_bar - e.rail_set
        dev = err / max(e.rail_set, 100.0)
        diag.mode06.set(0x81, 0x80, dev * 10000.0)
        self._low = self._low + dt if err < -c.RAIL_LOW_BAR and e.act.rail_metering > 0.97 else 0.0
        self._high = self._high + dt if err > c.RAIL_HIGH_BAR and e.act.rail_metering < 0.03 else 0.0
        self._ok = self._ok + dt if abs(err) < 100.0 else 0.0
        # leakage (intrusive, once per drive): in an overrun fuel cut, shut the metering valve for a second;
        # with nothing injected the rail only loses pressure through leaks
        can_test = (e.fuel.dfco and r.rail_bar > 350.0 and r.rpm > 1100.0 and not self._decay_done
                    and not e.regen_active and e.act.inj_post_mg == 0.0)  # post-injection drains the rail too
        if can_test and not e.rail_decay_test:
            e.rail_decay_test = True
            self._decay_t = 0.0
            self._decay = 0.0
            self._p_prev = None
        if e.rail_decay_test:
            if not e.fuel.dfco or e.act.inj_post_mg > 0.0:
                e.rail_decay_test = False  # fuel cut over: try again later
            else:
                self._decay_t += dt
                if self._decay_t >= 0.2 and self._p_prev is None:
                    self._p_prev = (r.rail_bar, self._decay_t)  # start, once the valve has shut
                done = self._decay_t >= 1.2 or (self._p_prev is not None and r.rail_bar < 0.4 * self._p_prev[0])
                if done and self._p_prev is not None:
                    p0, t0 = self._p_prev
                    self._decay = math.log(max(p0, 1.0) / max(r.rail_bar, 1.0)) / max(self._decay_t - t0, dt)
                    e.rail_decay_test = False
                    self._decay_done = True
                    diag.mode06.set(0x81, 0x81, self._decay * 1000.0)
                    diag.dtc.report("P0093", self._decay > c.RAIL_LEAK_DECAY)
        if self._low > c.RAIL_DEV_S:
            diag.dtc.report("P0087", True)
            e.limp_q = True
            self._low = 0.0
            self.completed()
        if self._high > c.RAIL_DEV_S:
            diag.dtc.report("P0088", True)
            e.limp_q = True
            self._high = 0.0
            self.completed()
        if self._ok > 60.0:
            for code in ("P0087", "P0088", "P0093"):
                diag.dtc.report(code, False)
            self._ok = 0.0
            self.completed()
        # cylinder balance at its limit: that injector (or cylinder) gives too much / too little
        for i in range(4):
            at_limit = abs(e.balance[i]) >= c.BALANCE_LIMIT_MG * 0.98
            self._bal[i] = self._bal[i] + dt if at_limit and e.air.idle_active else 0.0
            if self._bal[i] > c.BALANCE_DEV_S:
                diag.dtc.report(BALANCE_CODES[i], True)
                self._bal[i] = 0.0
        self.hint = "" if self.complete_this_cycle else f"rail pressure on target {self._ok:.0f}/60 s"


# ====================================================================== non-continuous
class DocMonitor(Monitor):
    """NMHC (oxidation) catalyst: at a steady warm cruise a short intrusive post-injection must heat the catalyst
    by what that fuel releases. The ECU models the catalyst outlet with and without the extra heat (first order,
    the catalyst's heat capacity over the exhaust's heat flow) and compares the measured rise with it."""

    key, name, bit = "catalyst", "NMHC catalyst", 0
    POST_MG = 2.0
    STEADY_S = 5.0
    TEST_S = 40.0

    def __init__(self) -> None:
        super().__init__()
        self._reset()

    def _reset(self) -> None:
        self.active = False
        self._t = 0.0
        self._steady = 0.0
        self._ref = 0.0
        self._out = 0.0  # modelled outlet temperature without the post-injection's heat
        self._exo = 0.0  # modelled rise from the post-injected fuel
        self._expected = 0.0

    def declare(self, diag: "Diagnostics") -> None:
        diag.mode06.declare(0x21, [(0x80, UAS_PCT, 4000, 65535)])

    def new_cycle(self) -> None:
        super().new_cycle()
        self._reset()

    def step(self, diag: "Diagnostics", dt: float) -> None:
        e, r = diag.ecm, diag.readings
        if self.complete_this_cycle:
            self.active = False
            return
        ok = (e.mode == "run" and r.ect_c > 70.0 and 40.0 < r.vss_kmh and 3.0 < e.q < 30.0 and not e.regen_active
              and not e.limp and not e.inputs.maf_failed and not e.inputs.egt_failed[1] and not e.inputs.egt_failed[2] and r.egt_c[1] > 200.0)
        if not ok:
            self._reset()
            self.hint = "needs a warm, steady cruise above 40 km/h (DOC inlet above 200 °C)"
            return
        self.enabled_this_cycle = True
        t_in, t_out = r.egt_c[1], r.egt_c[2]
        if not self.active:
            # wait for a steady inlet temperature
            if self._steady == 0.0 or abs(t_in - self._ref) > 15.0:
                self._ref = t_in
                self._steady = dt
            else:
                self._steady += dt
            self.hint = "waiting for steady exhaust temperatures"
            if self._steady >= self.STEADY_S:
                self.active = True
                self._t = 0.0
                self._out = t_out
                self._exo = 0.0
            return
        self._t += dt
        e.act.inj_post_mg = max(e.act.inj_post_mg, self.POST_MG)
        m_exh = (r.maf_gps + e.fuel.injected_gps) / 1000.0
        cap_flow = max(m_exh * 1150.0, 1.0)
        tau = e.cal.DOC_HEAT_J_K / cap_flow
        hc = self.POST_MG * 4.0 * 1.0e-6 * r.rpm / 120.0
        a = min(1.0, dt / tau)
        self._out += (t_in - self._out) * a
        self._exo += (hc * 42.8e6 / cap_flow - self._exo) * a
        self._expected = self._exo
        self.hint = f"post-injection test {self._t:.0f}/{self.TEST_S:.0f} s"
        if self._t >= self.TEST_S:
            rise = t_out - self._out
            share = clamp(rise / max(self._exo, 1.0), 0.0, 5.0)
            diag.mode06.set(0x21, 0x80, share * 10000.0)
            diag.dtc.report("P0420", share < 0.4)
            self.completed()
            self.active = False
            e.act.inj_post_mg = 0.0


class BoostMonitor(Monitor):
    """Boost pressure: overboost (P0234), underboost (P0299), slow response (P2263)."""

    key, name, bit = "boost", "Boost pressure", 3

    def __init__(self) -> None:
        super().__init__()
        self._over = self._under = self._good = 0.0
        self._step_t: float | None = None
        self._step_target = 0.0
        self._prev_set = 101.0

    def declare(self, diag: "Diagnostics") -> None:
        diag.mode06.declare(0x85, [(0x80, UAS_PCT_SIGNED, -1500, 1500), (0x81, UAS_MS, 0, 4000)])

    def new_cycle(self) -> None:
        super().new_cycle()
        self._over = self._under = self._good = 0.0
        self._step_t = None

    def step(self, diag: "Diagnostics", dt: float) -> None:
        e, r = diag.ecm, diag.readings
        c = e.cal
        if e.mode != "run" or e.inputs.boost_failed or not e.boost_closed_loop:
            self._over = self._under = 0.0
            self._step_t = None
            self._prev_set = e.boost_set
            if not self.complete_this_cycle:
                self.hint = "needs load with boost (closed-loop boost control)"
            return
        self.enabled_this_cycle = True
        err = r.map_kpa - e.boost_set
        self._over = self._over + dt if err > c.OVERBOOST_KPA else 0.0
        vgt_limit = e.act.vgt_cmd >= c.VGT_MAX - 0.02
        self._under = self._under + dt if err < -c.UNDERBOOST_KPA and vgt_limit and e.boost_set > 150.0 else 0.0
        if self._over > c.BOOST_DEV_S:
            diag.dtc.report("P0234", True)
            e.limp_q = True
            self._over = 0.0
            self.completed()
        if self._under > c.BOOST_DEV_S:
            diag.dtc.report("P0299", True)
            e.limp_q = True
            self._under = 0.0
            self.completed()
        # response to a step in the setpoint: 90 % within 4 s
        if e.boost_set - self._prev_set > 1.5 and self._step_t is None and e.boost_set > 160.0:
            self._step_t = 0.0
            self._step_target = e.boost_set
            self._step_from = r.map_kpa
        self._prev_set = e.boost_set
        if self._step_t is not None:
            self._step_t += dt
            reached = r.map_kpa >= self._step_from + 0.9 * (self._step_target - self._step_from)
            if reached or self._step_t > 4.0:
                diag.mode06.set(0x85, 0x81, self._step_t * 1000.0)
                diag.dtc.report("P2263", not reached and e.boost_set >= self._step_target - 10.0)
                self._step_t = None
        if e.boost_set > 130.0 and abs(err) < 0.1 * e.boost_set:
            self._good += dt
            diag.mode06.set(0x85, 0x80, err / e.boost_set * 10000.0)
            if self._good > 3.0:
                for code in ("P0234", "P0299"):
                    diag.dtc.report(code, False)
                self.completed()
        self.hint = "" if self.complete_this_cycle else f"boost on target {self._good:.0f}/3 s (needs load)"


class ExhaustSensorMonitor(Monitor):
    """Wideband O2 before the DOC: in a fuel cut the exhaust is fresh air, so it must read lean (λ > 3) quickly."""

    key, name, bit = "o2", "Exhaust gas sensor", 5

    def __init__(self) -> None:
        super().__init__()
        self._t = 0.0

    def declare(self, diag: "Diagnostics") -> None:
        diag.mode06.declare(0x01, [(0x80, UAS_MS, 0, 4000)])

    def new_cycle(self) -> None:
        super().new_cycle()
        self._t = 0.0

    def step(self, diag: "Diagnostics", dt: float) -> None:
        e, r = diag.ecm, diag.readings
        if e.mode != "run" or not e.wb_ready or e.inputs.wb_failed:
            self._t = 0.0
            if not self.complete_this_cycle:
                self.hint = "needs a warm sensor and an overrun fuel cut"
            return
        if not e.fuel.dfco or r.rpm < 1200.0:
            self._t = 0.0
            return
        self.enabled_this_cycle = True
        self._t += dt
        if r.wb_lambda > 3.0:
            diag.mode06.set(0x01, 0x80, self._t * 1000.0)
            if self._t < 4.0:
                diag.dtc.report("P0133", False)
                self.completed()
            self._t = -1e9  # judged for this fuel cut
        elif self._t > 4.0:
            diag.mode06.set(0x01, 0x80, 4000.0)
            diag.dtc.report("P0133", True)
            self.completed()
            self._t = -1e9
        if not self.complete_this_cycle:
            self.hint = "waiting for a fuel cut (lift off above 1,200 rpm)"


class PmFilterMonitor(Monitor):
    """Particulate filter: efficiency from the differential pressure (P2002), soot limit (P2463), regeneration
    frequency (P2459)."""

    key, name, bit = "pm_filter", "PM filter", 6

    def __init__(self) -> None:
        super().__init__()
        self._t = 0.0
        self._ratio_sum = 0.0
        self._n = 0

    def declare(self, diag: "Diagnostics") -> None:
        diag.mode06.declare(0xB0, [(0x80, UAS_PCT, 4000, 65535), (0x81, UAS_PCT, 0, 12500)])

    def new_cycle(self) -> None:
        super().new_cycle()
        self._t = 0.0
        self._ratio_sum = 0.0
        self._n = 0

    def step(self, diag: "Diagnostics", dt: float) -> None:
        e, r = diag.ecm, diag.readings
        c = e.cal
        if e.mode != "run":
            return
        diag.mode06.set(0xB0, 0x81, e.soot_est_g / c.SOOT_REGEN_START_G * 10000.0)
        if e.soot_est_g > c.SOOT_LIMIT_G:
            diag.dtc.report("P2463", True)
        km = e.regen_km
        if len(km) >= 3 and km[-1] - km[-3] < 2.0 * c.REGEN_TOO_OFTEN_KM and e.regen_active and e.regen_t < 1.0:
            diag.dtc.report("P2459", True)
        flow = e.exhaust_flow_m3s(r)
        if e.inputs.dp_failed or flow < c.DPF_DP_MIN_FLOW_M3S or e.regen_active:
            if not self.complete_this_cycle:
                self.hint = "needs exhaust flow (driving under load) and a working pressure sensor"
            return
        self.enabled_this_cycle = True
        clean = c.DPF_K_CLEAN * flow
        self._ratio_sum += r.dpf_dp_kpa / max(clean, 0.05) * dt
        self._t += dt
        if self._t >= 10.0:
            ratio = self._ratio_sum / self._t
            diag.mode06.set(0xB0, 0x80, ratio * 10000.0)
            diag.dtc.report("P2002", ratio < c.DPF_EFF_RATIO)
            if e.soot_est_g <= c.SOOT_LIMIT_G:
                diag.dtc.report("P2463", False)
            self.completed()
            self._t = 0.0
            self._ratio_sum = 0.0
        if not self.complete_this_cycle:
            self.hint = f"filter check {self._t:.0f}/10 s"


class DieselEgrMonitor(Monitor):
    """EGR flow: with the valve shut the MAF must match the cylinder-filling model (else EGR leaks through:
    P0402); with it well open the MAF must fall (else no EGR flows: P0401)."""

    key, name, bit = "egr_vvt", "EGR system", 7

    def __init__(self) -> None:
        super().__init__()
        self._closed: list[float] = []
        self._open: list[float] = []
        self._t_closed = self._t_open = 0.0
        self._done_closed = self._done_open = False

    def declare(self, diag: "Diagnostics") -> None:
        diag.mode06.declare(0x31, [(0x80, UAS_PCT, 8500, 12000), (0x81, UAS_PCT, 0, 9300)])

    def new_cycle(self) -> None:
        super().new_cycle()
        self._closed, self._open = [], []
        self._t_closed = self._t_open = 0.0
        self._done_closed = self._done_open = False

    def step(self, diag: "Diagnostics", dt: float) -> None:
        e, r = diag.ecm, diag.readings
        c = e.cal
        if e.mode != "run" or e.inputs.maf_failed or e.inputs.boost_failed or e.t_run < 20.0 or r.ect_c < 60.0 \
                or abs(e.boost_rate) > 8.0 or r.rpm < 1000.0:
            e.egr_intrusive_close = False
            if not self.complete_this_cycle:
                self.hint = "needs a warm engine at steady part load"
            return
        model = e.cyl_flow_model(r.rpm, r.map_kpa, r.charge_c)
        if model < 8.0:
            return
        ratio = r.maf_gps / model
        self.enabled_this_cycle = True
        cmd = e.act.egr_cmd
        # intrusive: at a steady part load with EGR flowing, shut it for a few seconds to check the closed case
        want_close = not self._done_closed and self._done_open and 0.05 < e.egr_rate
        e.egr_intrusive_close = want_close or (e.egr_intrusive_close and self._t_closed < 5.0 and not self._done_closed)
        if e.egr_intrusive_close and cmd > 0.01:
            return  # the valve is still closing
        if cmd < 0.01 and e.egr_rate == 0.0 and (r.egr_pos > 0.05 or e.inputs.egr_pos_failed or self._t_closed > 0):
            # valve commanded shut but the position sensor sees it open: judge the flow
            self._t_closed += dt
            self._closed.append(ratio)
        elif cmd < 0.01 and e.egr_rate == 0.0 and r.egr_pos <= 0.05:
            self._done_closed = True  # shut and the sensor agrees: nothing leaks through the valve
        elif cmd > 0.3 and e.egr_rate > 0.15:
            self._t_open += dt
            self._open.append(ratio)
        if self._t_closed >= 5.0:
            avg = sum(self._closed) / len(self._closed)
            diag.mode06.set(0x31, 0x80, avg * 10000.0)
            diag.dtc.report("P0402", avg < c.EGR_FLOW_HIGH_RATIO)
            self._closed, self._t_closed = [], 0.0
            self._done_closed = True
        if self._t_open >= 5.0:
            avg = sum(self._open) / len(self._open)
            diag.mode06.set(0x31, 0x81, avg * 10000.0)
            diag.dtc.report("P0401", avg > c.EGR_FLOW_LOW_RATIO)
            self._open, self._t_open = [], 0.0
            self._done_open = True
        if self._done_closed and self._done_open:
            self.completed()
            self._done_closed = self._done_open = False
        if not self.complete_this_cycle:
            self.hint = "needs part load with EGR open, and load with EGR closed"


def build_diesel_monitors() -> list[Monitor]:
    return [
        DieselMisfireMonitor(),
        DieselFuelSystemMonitor(),
        ComponentsMonitor(),
        DocMonitor(),
        _mk(UnsupportedMonitor, "nox", "NOx/SCR", 1),
        BoostMonitor(),
        ExhaustSensorMonitor(),
        PmFilterMonitor(),
        DieselEgrMonitor(),
    ]
