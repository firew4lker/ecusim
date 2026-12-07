# SPDX-License-Identifier: GPL-3.0-or-later
"""Data passed between the driver, the plant, the sensors and the ECU."""

from __future__ import annotations

from dataclasses import dataclass, field

KEY_OFF = "off"
KEY_ACC = "acc"
KEY_ON = "on"
KEY_START = "start"


@dataclass
class Environment:
    ambient_c: float = 15.0
    baro_kpa: float = 101.3
    fuel_octane: float = 95.0


@dataclass
class DriverInputs:
    key: str = KEY_OFF
    pedal: float = 0.0  # accelerator 0..1
    brake: float = 0.0  # 0..1
    clutch: float = 0.0  # 0 = released (engaged), 1 = fully pressed
    gear: int = 0  # manual: requested gear (0 = neutral, -1 = reverse, 1..6); automatic in M: requested gear
    selector: str = "P"  # automatic: P R N D M
    handbrake: bool = False
    ac: bool = False
    lights: bool = False

    @property
    def ecu_powered(self) -> bool:
        return self.key in (KEY_ON, KEY_START)

    @property
    def starter(self) -> bool:
        return self.key == KEY_START


@dataclass
class Actuators:
    """Everything the ECU drives."""

    throttle_target: float = 0.0  # 0..1 of opening beyond the rest stop
    pw_ms: list[float] = field(default_factory=lambda: [0.0, 0.0, 0.0, 0.0])
    spark_deg: float = 0.0  # deg BTDC
    fuel_pump: bool = False
    fan: int = 0  # 0 off, 1 low, 2 high
    wb_heater: bool = False
    nb_heater: bool = False
    vvt_target_deg: float = 0.0
    purge_duty: float = 0.0
    vent_closed: bool = False  # EVAP canister vent valve (normally open)
    throttle_enable: bool = True  # False = motor off, throttle springs to its limp position
    alternator_enable: bool = False
    # Diesel (DESIGN §17.4); unused on the petrol engine
    inj_main_mg: list[float] = field(default_factory=lambda: [0.0, 0.0, 0.0, 0.0])  # per cylinder, mg/stroke
    inj_pilot_mg: float = 0.0
    inj_post_mg: float = 0.0  # late post-injection: burns in the oxidation catalyst (regeneration)
    inj_soi_deg: float = 0.0  # main injection start, ° BTDC
    inj_rail_ref_bar: float = 0.0  # rail pressure the ECU timed the injectors for (its sensor reading)
    rail_metering: float = 0.0  # inlet metering valve 0..1 (share of the pump's delivery)
    rail_pcv: float = 0.0  # pressure-control valve 0..1 (open = spill to return)
    vgt_cmd: float = 0.0  # 0 = vanes open, 1 = vanes closed (most boost)
    egr_cmd: float = 0.0  # EGR valve 0..1
    intake_throttle: float = 1.0  # 1 = fully open
    glow: bool = False  # glow-plug module output


@dataclass
class TcmReadings:
    """What the transmission control module sees through its own sensors."""

    tss_rpm: float = 0.0  # input (turbine) speed sensor
    oss_rpm: float = 0.0  # output speed sensor (gearbox output, before the final drive)
    tft_c: float = 15.0  # transmission fluid temperature
    tft_v: float = 3.0
    range: str = "P"  # range (selector) switch: P R N D M, or "?" for an invalid code
    tss_ok: bool = True  # signal present
    oss_ok: bool = True
    solenoid_ok: list[bool] = field(default_factory=lambda: [True, True, True, True])  # shift solenoids A-D
    brake_switch: bool = False


@dataclass
class Readings:
    """What the ECU sees through its sensors (engineering units after the ECU's own scaling)."""

    maf_gps: float = 0.0
    map_kpa: float = 101.3
    iat_c: float = 15.0
    ect_c: float = 15.0
    oil_c: float = 15.0
    tps_a_pct: float = 14.0  # absolute, % of 5 V
    tps_b_pct: float = 86.0
    app_d_pct: float = 15.0
    app_e_pct: float = 7.5
    rpm: float = 0.0
    crank_revs: float = 0.0
    cam_deg: float = 0.0
    wb_lambda: float = 1.0
    wb_pump_ma: float = 0.0
    wb_element_c: float = 15.0
    nb_volts: float = 0.45
    nb_element_c: float = 15.0
    vbatt: float = 12.6
    vss_kmh: float = 0.0
    fuel_level_pct: float = 60.0
    brake_switch: bool = False
    clutch_switch: bool = False
    neutral_switch: bool = False  # manual gearbox in neutral
    knock: float = 0.0
    misfire_counts: list[int] = field(default_factory=lambda: [0, 0, 0, 0])  # cumulative, from CKP analysis
    # Raw signal voltages (the ECU range-checks these)
    maf_v: float = 1.0
    map_v: float = 4.65
    ect_v: float = 2.6
    iat_v: float = 2.6
    tps_a_v: float = 0.7
    tps_b_v: float = 4.3
    app_d_v: float = 0.75
    app_e_v: float = 0.375
    tank_v: float = 2.5
    fuel_level_v: float = 2.2
    tank_pa: float = 0.0
    # Signal presence / driver diagnostics
    ckp_ok: bool = True
    cmp_ok: bool = True
    cam_active: bool = False  # cam sensor sees teeth passing
    wb_signal_ok: bool = True
    wb_heater_ok: bool = True
    nb_heater_ok: bool = True
    knock_ok: bool = True
    injector_ok: list[bool] = field(default_factory=lambda: [True, True, True, True])
    coil_ok: list[bool] = field(default_factory=lambda: [True, True, True, True])
    fan_ok: bool = True
    # Diesel (DESIGN §17.4). The boost sensor is the MAP channel (map_kpa / map_v), with a 300 kPa range.
    baro_kpa: float = 101.3  # the diesel ECU's own barometric sensor
    rail_v: float = 0.5
    rail_bar: float = 0.0
    charge_c: float = 15.0  # charge air temperature (in the boost sensor)
    charge_v: float = 2.6
    dpf_dp_v: float = 0.5
    dpf_dp_kpa: float = 0.0
    egt_c: list[float] = field(default_factory=lambda: [15.0, 15.0, 15.0])  # before turbo, before DOC, before DPF
    egt_v: list[float] = field(default_factory=lambda: [0.5, 0.5, 0.5])
    fuel_temp_c: float = 15.0
    fuel_temp_v: float = 2.6
    egr_pos: float = 0.0  # 0..1
    egr_pos_v: float = 0.5
    vgt_pos: float = 0.0  # 0..1
    intake_throttle_pos: float = 1.0
    glow_ok: list[bool] = field(default_factory=lambda: [True, True, True, True])  # glow-plug module diagnosis
    glow_module_ok: bool = True
    metering_ok: bool = True  # inlet metering valve driver stage
    vgt_ok: bool = True  # VGT actuator driver stage
    egr_ok: bool = True  # EGR actuator driver stage
    cyl_speed_dev: list[float] = field(default_factory=lambda: [0.0, 0.0, 0.0, 0.0])  # per-cylinder crank speed
    # deviation at idle (rpm, + = cylinder gives more than average), for cylinder balance


@dataclass
class HybridReadings:
    """What the hybrid control module (HCM) and battery module (BMS) see through their own sensors (DESIGN §18)."""

    mg1_rpm: float = 0.0  # resolvers
    mg2_rpm: float = 0.0
    mg1_ok: bool = True
    mg2_ok: bool = True
    mg1_temp_c: float = 15.0
    mg2_temp_c: float = 15.0
    inverter_temp_c: float = 15.0
    batt_v: float = 0.0  # pack voltage (after the contactors: 0 while they are open)
    batt_v_cells: float = 220.0  # pack voltage measured on the cell side
    batt_a: float = 0.0  # + = discharging
    batt_temp_c: list[float] = field(default_factory=lambda: [15.0, 15.0, 15.0])
    batt_temp_v: list[float] = field(default_factory=lambda: [2.6, 2.6, 2.6])
    module_v: list[float] = field(default_factory=lambda: [55.0, 55.0, 55.0, 55.0])
    insulation_kohm: float = 5000.0
    hvil_ok: bool = True
    precharged: bool = False  # bus voltage has reached the pack voltage
    dcdc_ok: bool = True
    inv_pump_ok: bool = True  # inverter coolant pump speed feedback
    aux_v: float = 12.6  # 12 V system
    fan_ok: bool = True
    # plug-in
    plug_state: str = "none"  # none, connected, charging (pilot signal)
    charger_ok: bool = True
    port_locked: bool = False


@dataclass
class HybridCommand:
    """What the HCM and BMS command: motor torques, how much of the braking is friction, contactors."""

    mg1_nm: float = 0.0
    mg2_nm: float = 0.0
    friction_share: float = 1.0  # of the driver's brake demand, the rest is regeneration
    contactors: bool = False
    precharge: bool = False
    batt_fan: float = 0.0  # 0..1
    dcdc: bool = False
    park: bool = True
    charge_w: float = 0.0  # plug-in: AC power the charger draws
    port_lock: bool = False
