# SPDX-License-Identifier: GPL-3.0-or-later
"""Physical description of the 1.6 L common-rail turbo diesel (the plant), see docs/DESIGN.md §17.

The ECU has its own calibration in ``ecusim.ecu.diesel.cal``.
"""

from __future__ import annotations

from dataclasses import dataclass

from .engine import EngineSpec


@dataclass
class DieselSpec(EngineSpec):
    """Fields shared with the petrol ``EngineSpec`` (thermal, electrical, starter...) keep their meaning; the
    petrol-only ones (throttle body, port injectors) are unused."""

    displacement_m3: float = 1.598e-3
    compression_ratio: float = 16.0
    inertia_kgm2: float = 0.21  # dual-mass flywheel
    compression_loss_nm: float = 14.0
    starter_stall_nm: float = 110.0
    starter_noload_rpm: float = 300.0
    starter_current_a: float = 260.0
    lhv_j_per_kg: float = 42.8e6
    afr_stoich: float = 14.5
    eta_ind_peak: float = 0.47
    ve: float = 0.92  # volumetric efficiency (unthrottled, 4 valves)

    # Intake: air filter/compressor inlet duct, intercooler + pipes + manifold volume, intake throttle
    intake_duct_cda_m2: float = 1.6e-3  # flow area through the stationary compressor and ducts
    intake_volume_m3: float = 4.5e-3
    intake_throttle_tau_s: float = 0.08
    intercooler_eff: float = 0.80

    # Turbocharger (variable geometry)
    turbo_inertia: float = 2.6e-5  # kg m²
    turbo_ref_rpm: float = 200000.0
    turbo_max_rpm: float = 235000.0
    comp_flow_ref_kgps: float = 0.20  # flow scale of the compressor map at the reference speed
    comp_pr_ref: float = 2.4  # shut-off pressure-ratio rise at the reference speed (PR_max = 1 + this·n²)
    comp_eff: float = 0.72
    turbine_eff: float = 0.66
    turbine_area_open_m2: float = 5.6e-4  # VGT vanes fully open
    turbine_area_closed_frac: float = 0.22  # vanes fully closed: this fraction of the open area
    turbo_bearing_k: float = 7.0e-7  # W per (rad/s)²
    vgt_tau_s: float = 0.15

    # EGR
    egr_cda_max_m2: float = 2.2e-4
    egr_cooler_eff: float = 0.70
    egr_tau_s: float = 0.10

    # Exhaust after the turbine: DOC + DPF in one can, then the silencer
    silencer_k: float = 3.5e5  # Pa per (kg/s)²
    dpf_k_clean: float = 46.0  # kPa per m³/s of exhaust (clean substrate)
    dpf_k_soot: float = 2.3  # kPa per m³/s per g of soot
    dpf_k_ash: float = 1.6  # kPa per m³/s per g of ash
    doc_heat_capacity_j_k: float = 2600.0
    dpf_heat_capacity_j_k: float = 6500.0
    dpf_soot_limit_g: float = 24.0  # loading where the maker wants a regeneration at the latest
    soot_per_fuel: float = 0.0009  # g soot per g fuel in normal running (engine out)

    # Common rail
    rail_volume_m3: float = 3.2e-5
    fuel_bulk_modulus_pa: float = 1.6e9
    fuel_density: float = 830.0
    pump_m3_per_rev: float = 2.0e-7  # high-pressure pump delivery per crank revolution, metering valve open
    rail_leak_m3_per_pa_s: float = 5.5e-15  # injector leak-back (and pump internal leakage)
    pcv_flow_k: float = 4.0e-10  # pressure-control valve: m³/s per sqrt(Pa) when fully open
    rail_max_pa: float = 2.0e8

    # Glow plugs
    glow_tau_s: float = 1.8
    glow_tip_max_c: float = 1050.0

    # Thermal: a diesel sends less heat to the coolant at light load
    coolant_fuel_fraction: float = 0.24
    coolant_heat_capacity_j_k: float = 26000.0
    oil_heat_capacity_j_k: float = 9000.0
    cat_front_heat_capacity_j_k: float = 2600.0

    battery_capacity_ah: float = 72.0


DIESEL_SPEC = DieselSpec()


def fmep_diesel_bar(rpm: float) -> float:
    """Friction mean effective pressure: higher than the petrol (compression, high-pressure pump)."""
    k = rpm / 1000.0
    return 1.15 + 0.12 * k + 0.022 * k * k
