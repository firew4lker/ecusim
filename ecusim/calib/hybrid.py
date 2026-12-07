# SPDX-License-Identifier: GPL-3.0-or-later
"""Physical description of the power-split hybrid and plug-in hybrid (the plant), see docs/DESIGN.md §18.

The engine is the 2.0 L petrol in an efficiency (Atkinson-cycle) tune; this file describes what the hybrid adds:
the planetary power split, the two motor-generators, the high-voltage battery, the DC-DC converter and the
charger. The control modules (HCM, BMS) have their own calibrations.
"""

from __future__ import annotations

from dataclasses import dataclass

from ..core.tables import Table1D

# Lithium-ion cell open-circuit voltage by state of charge (0..1)
CELL_OCV = Table1D([0.0, 0.05, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0],
                   [3.20, 3.40, 3.48, 3.57, 3.62, 3.66, 3.71, 3.78, 3.86, 3.95, 4.05, 4.18])


@dataclass
class HybridSpec:
    plug_in: bool = False
    # Power split: engine on the carrier, MG1 on the sun, the output (and MG2 through a reduction) on the ring
    sun_teeth: int = 30
    ring_teeth: int = 78
    ring_to_wheel: float = 3.27  # counter gear and final drive
    mg2_reduction: float = 2.64  # MG2 speed / ring speed
    one_way_clutch: bool = False  # holds the engine still so MG1 can drive too (plug-in)

    # Motor-generators: peak torque, power, top speed, rotor inertia, efficiency
    mg1_torque_nm: float = 75.0
    mg1_power_kw: float = 40.0
    mg1_max_rpm: float = 13000.0
    mg1_inertia: float = 0.020
    mg2_torque_nm: float = 165.0
    mg2_power_kw: float = 70.0
    mg2_max_rpm: float = 17000.0
    mg2_inertia: float = 0.030
    motor_eff: float = 0.92

    # High-voltage battery (lithium-ion, cells in series, 4 modules)
    cells: int = 60
    cell_ah: float = 6.5
    cell_r_ohm: float = 0.0015  # at 25 °C, new (≈ 0.09 Ω for the pack)
    modules: int = 4
    batt_heat_j_k: float = 25000.0
    batt_ua_w_k: float = 2.0  # to the air around it
    batt_fan_ua_w_k: float = 14.0  # with the cooling fan at full speed
    soc_initial: float = 0.55

    # 12 V: the DC-DC converter replaces the alternator
    dcdc_max_a: float = 120.0
    dcdc_eff: float = 0.93

    # Charger (plug-in)
    charger_eff: float = 0.90

    @property
    def nominal_v(self) -> float:
        return self.cells * 3.7

    @property
    def capacity_kwh(self) -> float:
        return self.nominal_v * self.cell_ah / 1000.0


HYBRID_SPEC = HybridSpec()
PLUGIN_SPEC = HybridSpec(
    plug_in=True,
    one_way_clutch=True,
    mg1_torque_nm=90.0,
    mg1_power_kw=50.0,
    mg2_torque_nm=205.0,
    mg2_power_kw=120.0,
    cells=96,
    cell_ah=40.0,
    cell_r_ohm=0.0008,
    batt_heat_j_k=160000.0,
    batt_ua_w_k=4.0,
    batt_fan_ua_w_k=60.0,  # liquid cooling loop
    soc_initial=0.90,
)
