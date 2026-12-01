# SPDX-License-Identifier: GPL-3.0-or-later
"""Diesel ECU calibration (DESIGN §17.5). Values a calibration engineer would have mapped on the dyno."""

from __future__ import annotations

from ...core.tables import Table1D, Table2D
from ..cal import Calibration

# --- Physical constants the ECU assumes -------------------------------------------------------
DISPLACEMENT_M3 = 1.598e-3
VE_NOMINAL = 0.92
LHV_J_PER_KG = 42.8e6
AFR_STOICH = 14.5
ETA_IND = 0.45  # for the torque model behind PIDs 61/62
REF_TORQUE_NM = 270.0  # engine reference torque (peak), PID 63
FULL_Q_MG = 50.0  # quantity for 100 % calculated load

# --- Modes ------------------------------------------------------------------------------------
RUN_RPM = 500.0
STALL_RPM = 250.0
SYNC_REVS = 2.0
TACH_RED_RPM = 4500.0
GOV_START_RPM = 4500.0  # full-load governor: quantity falls to zero at GOV_END_RPM
GOV_END_RPM = 5000.0

# --- Torque structure (quantities in mg per stroke) ---------------------------------------------
MAX_Q = Table1D([0, 800, 1000, 1250, 1500, 1750, 2000, 2500, 3000, 3500, 3750, 4000, 4500],
                [30, 30, 30, 36, 42, 46, 47, 47, 46, 42, 40, 38, 32])  # full-load (torque limit) curve
LAMBDA_SMOKE = Table1D([800, 1250, 1750, 2500, 4000], [1.40, 1.32, 1.27, 1.26, 1.30])  # smoke limiter
PEDAL_GAMMA = 1.3  # pedal → share of the full-load quantity
CRANK_Q = Table1D([-30, -10, 0, 20, 60, 90], [42, 36, 32, 26, 20, 18])
CRANK_RAIL_MIN_BAR = 150.0  # no injection below this (atomisation)
OVERRUN_CUT_RPM = 200.0  # above the idle target with the pedal released: fuel off
PILOT_MG = 1.4
PILOT_MAX_RPM = 3200.0
LIMP_Q_FRACTION = 0.55  # reduced power (pedal, rail or boost faults)

# --- Idle speed (governed by quantity) ----------------------------------------------------------
IDLE_BASE_RPM = Table1D([-30, -10, 0, 20, 40, 60, 80], [1000, 960, 930, 880, 840, 810, 800])
IDLE_Q_FF = Table1D([-30, 0, 20, 40, 60, 90], [9.0, 7.6, 6.9, 6.2, 5.6, 5.2])  # warm idle needs ~5 mg
IDLE_KP = 0.010  # mg per rpm
IDLE_KI = 0.020  # mg per rpm per s
IDLE_I_LIMIT = 6.0
AC_IDLE_UP_RPM = 50.0
AC_Q_MG = 1.0
DRIVE_Q_MG = 5.0  # automatic in D/R: the converter's load (~35 Nm at idle: the diesel's converter is tight)
REGEN_IDLE_RPM = 950.0
SERVICE_REGEN_RPM = 2000.0

# --- Injection timing (main start, ° BTDC) -------------------------------------------------------
_SOI_RPM = [800, 1500, 2500, 3500, 4500]
_SOI_Q = [5, 15, 30, 45]
SOI_BASE = Table2D(_SOI_RPM, _SOI_Q, [
    [3.0, 5.0, 7.0, 9.0, 11.0],
    [3.5, 5.5, 8.0, 10.0, 12.5],
    [4.0, 6.0, 8.5, 11.0, 13.5],
    [4.5, 6.5, 9.0, 11.5, 14.0],
])
SOI_COLD_ADVANCE = Table1D([-20, 0, 20, 40, 60], [5.0, 4.0, 2.5, 1.0, 0.0])

# --- Rail pressure (bar) ------------------------------------------------------------------------------
_RAIL_RPM = [800, 1250, 1750, 2250, 3000, 4000, 4500]
_RAIL_Q = [0, 10, 20, 30, 40, 50]
RAIL_SET = Table2D(_RAIL_RPM, _RAIL_Q, [
    [250, 330, 450, 560, 650, 700, 720],
    [300, 450, 620, 760, 900, 980, 1000],
    [380, 620, 850, 1020, 1200, 1300, 1320],
    [450, 780, 1080, 1300, 1480, 1580, 1600],
    [520, 920, 1280, 1500, 1680, 1760, 1780],
    [560, 1000, 1380, 1600, 1780, 1800, 1800],
])
RAIL_CRANK_BAR = 300.0
PUMP_M3_PER_REV = 2.0e-7  # pump capacity the ECU's feed-forward assumes
RAIL_LEAK_M3_PER_BAR = 5.5e-10  # assumed leak-back (per bar)
FUEL_DENSITY = 830.0
RAIL_KP = 0.0010  # metering per bar
RAIL_KI = 0.0030  # metering per bar per s
RAIL_I_LIMIT = 0.45
PCV_OPEN_ABOVE_BAR = 120.0  # spill when the rail is this far above its setpoint
RAIL_LOW_BAR = 250.0  # P0087: this far below the setpoint, metering at its limit
RAIL_HIGH_BAR = 250.0  # P0088
RAIL_DEV_S = 3.0
RAIL_LEAK_DECAY = 0.6  # P0093: rail pressure falling faster than this (1/s) with nothing taken out of it

# --- Boost (kPa absolute) and the VGT ------------------------------------------------------------------
_BOOST_RPM = [800, 1250, 1750, 2250, 3000, 3750, 4500]
_BOOST_Q = [0, 10, 20, 30, 40, 50]
BOOST_SET = Table2D(_BOOST_RPM, _BOOST_Q, [
    [100, 100, 102, 104, 106, 106, 104],
    [100, 104, 112, 125, 135, 135, 130],
    [101, 112, 140, 165, 175, 172, 165],
    [102, 125, 175, 200, 210, 205, 195],
    [103, 140, 205, 230, 240, 235, 220],
    [104, 150, 220, 240, 245, 240, 225],
])
VGT_FF = Table2D(_BOOST_RPM, _BOOST_Q, [
    [0.55, 0.45, 0.35, 0.30, 0.25, 0.20, 0.15],
    [0.65, 0.60, 0.50, 0.42, 0.36, 0.30, 0.25],
    [0.80, 0.75, 0.65, 0.55, 0.45, 0.38, 0.32],
    [0.88, 0.85, 0.72, 0.60, 0.48, 0.40, 0.32],
    [0.92, 0.88, 0.76, 0.60, 0.46, 0.36, 0.30],
    [0.92, 0.90, 0.76, 0.60, 0.44, 0.32, 0.28],
])
VGT_KP = 0.004  # per kPa
VGT_KI = 0.010  # per kPa per s
VGT_I_LIMIT = 0.40
VGT_KD = 0.0012  # per kPa/s: opens the vanes early while boost is rising fast (no overshoot)
VGT_MIN, VGT_MAX = 0.05, 0.95
BOOST_CLOSED_LOOP_MIN_KPA = 115.0  # below this setpoint the VGT is on its feed-forward only
OVERBOOST_KPA = 40.0  # P0234: this far above the setpoint
UNDERBOOST_KPA = 35.0  # P0299: this far below, VGT at its limit
BOOST_DEV_S = 3.0
OVERBOOST_PROTECT_Q = 0.6  # overboost: quantity cut to this share at once (turbo protection)
BARO_SENSOR_TOL_KPA = 10.0  # P0236: boost sensor vs barometric with the engine stopped

# --- EGR and intake throttle ------------------------------------------------------------------------------
_EGR_RPM = [800, 1250, 1750, 2500, 3250]
_EGR_Q = [0, 8, 16, 24, 32]
EGR_RATE = Table2D(_EGR_RPM, _EGR_Q, [
    [0.30, 0.30, 0.25, 0.15, 0.0],
    [0.38, 0.35, 0.28, 0.15, 0.0],
    [0.35, 0.30, 0.22, 0.10, 0.0],
    [0.22, 0.18, 0.12, 0.05, 0.0],
    [0.05, 0.03, 0.0, 0.0, 0.0],
])
EGR_MIN_ECT_C = 20.0
EGR_MAX_CHARGE_C = 90.0  # EGR is cut back above this charge-air temperature (hot intake, little cooling)
EGR_FF_GAIN = 1.4  # valve opening per unit of EGR rate
EGR_KP = 1.2  # valve per (relative MAF error)
EGR_KI = 1.5
EGR_I_LIMIT = 0.5
THROTTLE_MIN = 0.30  # the intake throttle closes this far at most to drive EGR
THROTTLE_KI = 0.8
EGR_FLOW_LOW_RATIO = 0.93  # P0401: MAF / model still above this with the valve well open
EGR_FLOW_HIGH_RATIO = 0.85  # P0402: MAF / model below this with the valve shut

# --- Glow plugs ---------------------------------------------------------------------------------------------
PREGLOW_S = Table1D([-30, -10, 0, 10, 20, 40], [10.0, 7.0, 5.0, 3.0, 2.0, 0.0])
POSTGLOW_S = Table1D([-30, -10, 0, 20, 40], [180.0, 150.0, 120.0, 40.0, 0.0])
GLOW_MAX_ECT_C = 60.0
POSTGLOW_MAX_RPM = 2500.0

# --- DPF management --------------------------------------------------------------------------------------
SOOT_PER_FUEL = 0.00089  # g soot per g fuel the model assumes (engine out × filtration)
SOOT_REGEN_START_G = 18.0
SOOT_REGEN_END_G = 2.5
SOOT_LAMP_G = 24.0  # DPF lamp: regeneration needed, drive at speed
SOOT_LIMIT_G = 30.0  # P2463
REGEN_TARGET_C = 620.0  # pre-DPF temperature during an active regeneration
REGEN_MIN_DOC_C = 200.0  # post-injection only once the DOC has lit off
REGEN_MIN_KMH = 25.0  # a normal regeneration needs the car moving (keeps going at idle once started)
REGEN_MAX_S = 1500.0
REGEN_POST_MAX_MG = 6.0
REGEN_POST_KP = 0.02  # mg per °C
REGEN_POST_KI = 0.004  # mg per °C per s
DPF_K_CLEAN = 46.0  # kPa per m³/s, clean substrate (the ECU's model)
DPF_K_SOOT = 2.3  # kPa per m³/s per g of soot
DPF_K_ASH_G = 2.0 * 1.6  # assumed ash contribution
DPF_EFF_RATIO = 0.40  # P2002: differential pressure below this share of a clean filter's
DPF_DP_MIN_FLOW_M3S = 0.04  # efficiency and sensor checks need at least this exhaust flow
REGEN_TOO_OFTEN_KM = 150.0  # P2459: two regenerations closer than this (three in a row)

# --- Cylinder balance (idle) ---------------------------------------------------------------------------
BALANCE_KI = 0.06  # mg per rpm per s
BALANCE_LIMIT_MG = 2.5
BALANCE_DEV_S = 10.0

# --- Thermal models ---------------------------------------------------------------------------------------
ECT_MODEL_HEAT_J_K = 26000.0
DOC_HEAT_J_K = 2600.0  # the DOC's heat capacity the catalyst test assumes
ECT_MODEL_LOSS_W_K = 15.0
ECT_MODEL_FUEL_FRACTION = 0.24

# --- Cooling fan -----------------------------------------------------------------------------------------
FAN_LOW_ON, FAN_LOW_OFF = 98.0, 94.0
FAN_HIGH_ON, FAN_HIGH_OFF = 105.0, 101.0

# --- Shared with the petrol diagnostics ------------------------------------------------------------------
VSS_TEST_MIN_LOAD = 0.15
VSS_TEST_MIN_RPM = 1400.0
WB_HEATER_DELAY_S = 2.0
WB_READY_C = 700.0


def calibration(overrides: dict | None = None) -> Calibration:
    values = {n: v for n, v in globals().items() if n.isupper()}
    unknown = set(overrides or {}) - set(values)
    if unknown:
        raise KeyError(f"unknown calibration names: {sorted(unknown)}")
    values.update(overrides or {})
    return Calibration(**values)
