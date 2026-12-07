# SPDX-License-Identifier: GPL-3.0-or-later
"""Engine variants (DESIGN §16): the 1.6 L is the base; a variant is the base plus its overrides.

Each variant changes the physical engine (``EngineSpec``), the ECU calibration that was mapped for it
(``ecusim.ecu.cal``) and the drivetrain parts matched to it (clutch, torque converter). Everything not listed
here is shared: same head design, sensors, gearboxes and diagnostic thresholds.
"""

from __future__ import annotations

from dataclasses import dataclass, field, replace

from ..core.tables import Table1D
from .engine import EngineSpec

DEFAULT_ENGINE = "1.6"


@dataclass(frozen=True)
class EngineVariant:
    key: str  # "1.6", "2.0": config.json, --engine
    name: str  # window title, cluster
    label: str  # Vehicle info choice
    calid: str  # Mode 09 calibration ID
    vin_code: str  # VIN positions 6-7 (engine code)
    spec: dict = field(default_factory=dict)  # EngineSpec overrides (the plant)
    cal: dict = field(default_factory=dict)  # ECU calibration overrides
    clutch_max_nm: float = 250.0  # manual gearbox clutch
    converter_k: float = 200.0  # automatic: torque converter capacity factor at stall, rpm/sqrt(Nm)
    gear_clutch_nm: float = 450.0  # automatic: gear clutch capacity, turbine side
    tcm_upshift_rpm: float = 6500.0  # automatic, M mode: upshift below the rev limiter
    tcm_shift_scale: float = 1.0  # automatic, D: the shift schedule's upper end (1 = the petrol's, up to 6,000 rpm)
    family: str = "petrol"  # "diesel": its own plant, sensors and ECM strategy (DESIGN §17); "hybrid" (§18)
    final_drive: float | None = None  # None: the car's standard final drive
    vehicle_mass_kg: float | None = None  # None: the car's standard mass
    hybrid: object = None  # HybridSpec for the hybrids (motors, battery, power split)


_K20 = 1.999 / 1.598  # displacement ratio, for values that scale with the engine's size

ENGINE_VARIANTS: dict[str, EngineVariant] = {
    "1.6": EngineVariant(key="1.6", name="1.6 DOHC", label="1.6 L (120 hp)", calid="SIM16DOHC-E0101", vin_code="16"),
    "2.0": EngineVariant(
        key="2.0",
        name="2.0 DOHC",
        label="2.0 L (145 hp)",
        calid="SIM20DOHC-E0101",
        vin_code="20",
        spec=dict(
            displacement_m3=1.999e-3,
            manifold_volume_m3=3.0e-3,
            throttle_cda_full_m2=2.1e-3,  # 58 mm throttle body
            inertia_kgm2=0.18,
            compression_loss_nm=7.5,
            injector_flow_mg_ms=3.45,  # ECU assumes 3.40
            coolant_heat_capacity_j_k=27000.0,
            oil_heat_capacity_j_k=9000.0,
            exh_manifold_heat_capacity_j_k=1350.0,
            cat_front_heat_capacity_j_k=190.0,
            cat_osc_nominal_g=0.75,
        ),
        cal=dict(
            DISPLACEMENT_M3=1.999e-3,
            MANIFOLD_VOLUME_M3=3.0e-3,
            FULL_CHARGE_G=1.184 * 0.49975,
            INJ_FLOW_MG_MS=3.40,
            THROTTLE_CDA_FULL=2.1e-3,
            REF_TORQUE_NM=196.0,  # measured peak, as the 1.6's 158
            IND_TORQUE_FULL_NM=round(178.0 * _K20, 1),
            REV_LIMIT_CUT=6500.0,
            REV_LIMIT_RESUME=6400.0,
            # idle air feed-forward: more friction to overcome (×1.15 of the 1.6's)
            IDLE_FF_GPS=Table1D([-30, 0, 15, 40, 70, 90], [6.9, 5.5, 4.95, 4.15, 3.45, 3.1]),
            DRIVE_AIR_GPS=1.25,  # the tighter converter loads the idle more
            DASHPOT_GPS=3.6,
            CAT_HEAT_AIR_GPS=3.6,
            ECT_MODEL_HEAT_J_K=27000.0,
            EGT_MODEL_FULL_GPS=119.0,
            VSS_TEST_MIN_LOAD=0.24,
        ),
        clutch_max_nm=300.0,
        converter_k=180.0,
        gear_clutch_nm=560.0,
        tcm_upshift_rpm=6300.0,
    ),
    "1.6d": EngineVariant(
        key="1.6d",
        name="1.6 CR turbo diesel",
        label="1.6 L common-rail turbo diesel (115 hp)",
        calid="SIM16CRTD-D0101",
        vin_code="D6",
        family="diesel",
        clutch_max_nm=330.0,
        converter_k=130.0,
        gear_clutch_nm=620.0,
        tcm_upshift_rpm=4200.0,
        tcm_shift_scale=0.65,  # full-throttle upshifts by about 4,400 rpm
        final_drive=3.65,
    ),
}


def _hybrid_variants() -> dict[str, EngineVariant]:
    """The power-split hybrid and plug-in hybrid (DESIGN §18): the 2.0 in its efficiency (Atkinson-cycle) tune."""
    from .hybrid import HYBRID_SPEC, PLUGIN_SPEC
    from .engine import VE_RPM

    base = ENGINE_VARIANTS["2.0"]
    atkinson = 0.86  # late intake-valve closing: less charge, more expansion
    spec = dict(base.spec, ve_scale=atkinson, eta_ind_peak=0.43)
    cal = dict(base.cal, VE_NOMINAL=Table1D(list(VE_RPM.xs), [y * atkinson for y in VE_RPM.ys]),
               REF_TORQUE_NM=175.0, IND_TORQUE_FULL_NM=round(178.0 * _K20 * atkinson * 0.43 / 0.40, 1),
               REV_LIMIT_CUT=5600.0, REV_LIMIT_RESUME=5500.0)
    common = dict(family="hybrid", spec=spec, cal=cal)
    return {
        "2.0h": EngineVariant(key="2.0h", name="2.0 hybrid", label="2.0 L hybrid (power split, eCVT)",
                              calid="SIM20HYB-E0101", vin_code="2H", vehicle_mass_kg=1420.0, hybrid=HYBRID_SPEC,
                              **common),
        "2.0p": EngineVariant(key="2.0p", name="2.0 plug-in hybrid", label="2.0 L plug-in hybrid (eCVT, 14 kWh)",
                              calid="SIM20PHV-E0101", vin_code="2P", vehicle_mass_kg=1600.0, hybrid=PLUGIN_SPEC,
                              **common),
    }


ENGINE_VARIANTS.update(_hybrid_variants())
ENGINES = tuple(ENGINE_VARIANTS)


def variant(engine: str) -> EngineVariant:
    try:
        return ENGINE_VARIANTS[engine]
    except KeyError:
        raise ValueError(f"engine must be one of {ENGINES}") from None


def engine_spec(engine: str) -> EngineSpec:
    """The physical engine for a variant."""
    v = variant(engine)
    if v.family == "diesel":
        from .diesel import DieselSpec

        return replace(DieselSpec(), **v.spec)
    return replace(EngineSpec(), **v.spec)


def ecu_calibration(engine: str):
    """The ECU calibration mapped for a variant (a fresh object: the ECU may hold it for its lifetime)."""
    v = variant(engine)
    if v.family == "diesel":
        from ..ecu.diesel.cal import calibration as diesel_calibration

        return diesel_calibration(v.cal)
    from ..ecu.cal import calibration

    return calibration(v.cal)
