# SPDX-License-Identifier: GPL-3.0-or-later
"""SAE J1979 Mode 01 PID registry: encoders (ECU side) and decoders (tester side) (DESIGN §7.4).

Encoders take the diagnostic snapshot dict built by ``ecusim.obd.datasource``.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Callable


def u8(x: float) -> int:
    return max(0, min(255, int(round(x))))


def u16(x: float) -> bytes:
    v = max(0, min(65535, int(round(x))))
    return bytes([v >> 8, v & 0xFF])


def s16(x: float) -> bytes:
    v = max(-32768, min(32767, int(round(x))))
    return (v & 0xFFFF).to_bytes(2, "big")


def pct8(x: float) -> bytes:
    return bytes([u8(x * 255.0 / 100.0)])


def temp8(x: float) -> bytes:
    return bytes([u8(x + 40.0)])


def trim8(x: float) -> bytes:
    return bytes([u8(x * 128.0 / 100.0 + 128.0)])


def _w(b: bytes) -> int:
    return (b[0] << 8) | b[1]


@dataclass(frozen=True)
class Pid:
    pid: int
    name: str
    unit: str
    length: int
    encode: Callable[[dict], bytes]
    decode: Callable[[bytes], object]


def _wb_volts(lam: float) -> float:
    return max(0.0, min(7.99, 2.5 + 2.0 * (lam - 1.0)))


def _enc_24(d: dict) -> bytes:
    if not d["wb_ready"]:
        return b"\x00\x00\x00\x00"
    lam = min(d["wb_lambda"], 1.999)
    return u16(lam * 32768.0) + u16(_wb_volts(lam) * 8192.0)


def _enc_34(d: dict) -> bytes:
    if not d["wb_ready"]:
        return b"\x00\x00\x80\x00"
    lam = min(d["wb_lambda"], 1.999)
    return u16(lam * 32768.0) + u16((d["wb_pump_ma"] + 128.0) * 256.0)


def t16(x: float) -> bytes:
    """Temperature, 0.1 °C per bit with a -40 °C offset (2 bytes)."""
    return u16((x + 40.0) * 10.0)


def _t16(b: bytes) -> float:
    return _w(b) / 10 - 40


def _enc_69(d: dict) -> bytes:  # commanded / actual EGR A and its error
    return bytes([0x07]) + pct8(d["egr_cmd"]) + pct8(d["egr_act"]) + trim8(d["egr_err"]) + b"\x00\x00\x00"


def _enc_6d(d: dict) -> bytes:  # fuel pressure control system: commanded / actual rail pressure, fuel temperature
    return bytes([0x07]) + u16(d["rail_set_kpa"] / 10.0) + u16(d["rail_kpa"] / 10.0) + temp8(d["fuel_temp"]) \
        + b"\x00" * 5


def _enc_70(d: dict) -> bytes:  # boost pressure control: commanded / actual (1/32 kPa), closed/open loop
    status = 0x20 if d["boost_closed_loop"] else 0x10
    return bytes([0x03 | status]) + u16(d["boost_set"] * 32.0) + u16(d["boost"] * 32.0) + b"\x00" * 4


def _enc_71(d: dict) -> bytes:  # VGT: commanded / actual position, closed loop
    return bytes([0x03 | (0x20 if d["boost_closed_loop"] else 0x10)]) + pct8(d["vgt_cmd"]) + pct8(d["vgt_act"]) \
        + b"\x00\x00"


def _enc_75(d: dict) -> bytes:  # turbocharger A temperatures: compressor in / out, turbine in / out
    return bytes([0x0F]) + temp8(d["turbo_in_c"]) + temp8(d["turbo_out_c"]) + t16(d["turbine_in_c"]) \
        + t16(d["turbine_out_c"])


def _enc_78(d: dict) -> bytes:  # exhaust temperatures bank 1, sensors 1-3
    e = d["egt"]
    return bytes([0x07]) + t16(e[0]) + t16(e[1]) + t16(e[2]) + b"\x00\x00"


def _enc_7a(d: dict) -> bytes:  # DPF bank 1: differential, inlet and outlet pressure
    return bytes([0x07]) + s16(d["dpf_dp"] * 100.0) + u16(d["dpf_in_kpa"] * 100.0) + u16(d["dpf_out_kpa"] * 100.0)


def _enc_8b(d: dict) -> bytes:  # diesel aftertreatment: regeneration status and trigger, average distance
    status = (0x01 | 0x02) if d["regen"] else 0x00  # in progress, active (not passive)
    return bytes([0x53, status]) + pct8(d["regen_trigger"]) + b"\x00\x00" + u16(d["regen_avg_km"])


def _enc_15(d: dict) -> bytes:
    v = bytes([u8(d["nb_volts"] * 200.0)])
    if d["fuel_status"] == 2 and d["nb_ready"]:
        return v + trim8(d["nb_trim_pct"])
    return v + b"\xff"


_DEFS: list[Pid] = [
    Pid(0x01, "Monitor status since DTCs cleared", "", 4, lambda d: bytes(d["mon01"]), lambda b: tuple(b)),
    Pid(0x03, "Fuel system status", "", 2, lambda d: bytes([d["fuel_status"], 0]), lambda b: (b[0], b[1])),
    Pid(0x04, "Calculated engine load", "%", 1, lambda d: pct8(d["calc_load"]), lambda b: b[0] * 100 / 255),
    Pid(0x05, "Engine coolant temperature", "°C", 1, lambda d: temp8(d["ect"]), lambda b: b[0] - 40),
    Pid(0x06, "Short term fuel trim bank 1", "%", 1, lambda d: trim8(d["stft"]), lambda b: (b[0] - 128) * 100 / 128),
    Pid(0x07, "Long term fuel trim bank 1", "%", 1, lambda d: trim8(d["ltft"]), lambda b: (b[0] - 128) * 100 / 128),
    Pid(0x0B, "Intake manifold absolute pressure", "kPa", 1, lambda d: bytes([u8(d["map"])]), lambda b: b[0]),
    Pid(0x0C, "Engine speed", "rpm", 2, lambda d: u16(d["rpm"] * 4.0), lambda b: _w(b) / 4),
    Pid(0x0D, "Vehicle speed", "km/h", 1, lambda d: bytes([u8(d["vss"])]), lambda b: b[0]),
    Pid(0x0E, "Timing advance", "°", 1, lambda d: bytes([u8((d["spark"] + 64.0) * 2.0)]), lambda b: b[0] / 2 - 64),
    Pid(0x0F, "Intake air temperature", "°C", 1, lambda d: temp8(d["iat"]), lambda b: b[0] - 40),
    Pid(0x10, "MAF air flow rate", "g/s", 2, lambda d: u16(d["maf"] * 100.0), lambda b: _w(b) / 100),
    Pid(0x11, "Throttle position", "%", 1, lambda d: pct8(d["tps_a"]), lambda b: b[0] * 100 / 255),
    Pid(0x13, "Oxygen sensors present", "", 1, lambda d: bytes([d.get("o2_present", 0x03)]), lambda b: b[0]),
    Pid(0x15, "O2 B1S2 voltage / trim", "V,%", 2, _enc_15,
        lambda b: (b[0] / 200, None if b[1] == 0xFF else (b[1] - 128) * 100 / 128)),
    Pid(0x1C, "OBD standard", "", 1, lambda d: bytes([d["obd_standard"]]), lambda b: b[0]),
    Pid(0x1F, "Run time since engine start", "s", 2, lambda d: u16(d["run_time"]), lambda b: _w(b)),
    Pid(0x21, "Distance with MIL on", "km", 2, lambda d: u16(d["dist_mil"]), lambda b: _w(b)),
    Pid(0x24, "O2 S1 equivalence ratio / voltage", "λ,V", 4, _enc_24,
        lambda b: (_w(b[0:2]) * 2 / 65536, _w(b[2:4]) * 8 / 65536)),
    Pid(0x2E, "Commanded evaporative purge", "%", 1, lambda d: pct8(d["purge"]), lambda b: b[0] * 100 / 255),
    Pid(0x2F, "Fuel tank level input", "%", 1, lambda d: pct8(d["fuel_level"]), lambda b: b[0] * 100 / 255),
    Pid(0x30, "Warm-ups since codes cleared", "", 1, lambda d: bytes([u8(d["warmups"])]), lambda b: b[0]),
    Pid(0x31, "Distance since codes cleared", "km", 2, lambda d: u16(d["dist_clear"]), lambda b: _w(b)),
    Pid(0x32, "Evap system vapour pressure", "Pa", 2, lambda d: s16(d["evap_pa"] * 4.0),
        lambda b: int.from_bytes(b[:2], "big", signed=True) / 4),
    Pid(0x33, "Absolute barometric pressure", "kPa", 1, lambda d: bytes([u8(d["baro"])]), lambda b: b[0]),
    Pid(0x34, "O2 S1 equivalence ratio / current", "λ,mA", 4, _enc_34,
        lambda b: (_w(b[0:2]) * 2 / 65536, _w(b[2:4]) / 256 - 128)),
    Pid(0x3C, "Catalyst temperature B1S1", "°C", 2, lambda d: u16((d["cat_temp"] + 40.0) * 10.0),
        lambda b: _w(b) / 10 - 40),
    Pid(0x41, "Monitor status this drive cycle", "", 4, lambda d: bytes(d["mon41"]), lambda b: tuple(b)),
    Pid(0x42, "Control module voltage", "V", 2, lambda d: u16(d["vbatt"] * 1000.0), lambda b: _w(b) / 1000),
    Pid(0x43, "Absolute load value", "%", 2, lambda d: u16(d["abs_load"] * 255.0 / 100.0), lambda b: _w(b) * 100 / 255),
    Pid(0x44, "Commanded equivalence ratio", "λ", 2, lambda d: u16(min(d["lambda_cmd"], 1.999) * 32768.0),
        lambda b: _w(b) * 2 / 65536),
    Pid(0x45, "Relative throttle position", "%", 1, lambda d: pct8(d["tps_rel"]), lambda b: b[0] * 100 / 255),
    Pid(0x46, "Ambient air temperature", "°C", 1, lambda d: temp8(d["ambient"]), lambda b: b[0] - 40),
    Pid(0x47, "Absolute throttle position B", "%", 1, lambda d: pct8(d["tps_b"]), lambda b: b[0] * 100 / 255),
    Pid(0x49, "Accelerator pedal position D", "%", 1, lambda d: pct8(d["app_d"]), lambda b: b[0] * 100 / 255),
    Pid(0x4A, "Accelerator pedal position E", "%", 1, lambda d: pct8(d["app_e"]), lambda b: b[0] * 100 / 255),
    Pid(0x4C, "Commanded throttle actuator", "%", 1, lambda d: pct8(d["throttle_cmd"]), lambda b: b[0] * 100 / 255),
    Pid(0x4D, "Time run with MIL on", "min", 2, lambda d: u16(d["time_mil"]), lambda b: _w(b)),
    Pid(0x4E, "Time since codes cleared", "min", 2, lambda d: u16(d["time_clear"]), lambda b: _w(b)),
    Pid(0x51, "Fuel type", "", 1, lambda d: bytes([d.get("fuel_type", 0x01)]), lambda b: b[0]),
    Pid(0x5B, "Hybrid battery pack remaining life", "%", 1, lambda d: pct8(d["batt_life"]), lambda b: b[0] * 100 / 255),
    Pid(0x5C, "Engine oil temperature", "°C", 1, lambda d: temp8(d["oil"]), lambda b: b[0] - 40),
    Pid(0x5E, "Engine fuel rate", "L/h", 2, lambda d: u16(d["fuel_rate"] * 20.0), lambda b: _w(b) / 20),
    # Torque and transmission (DESIGN §15.5, §15.7)
    Pid(0x61, "Driver's demand engine torque", "%", 1, lambda d: bytes([u8(d["drv_torque_pct"] + 125.0)]),
        lambda b: b[0] - 125),
    Pid(0x62, "Actual engine torque", "%", 1, lambda d: bytes([u8(d["act_torque_pct"] + 125.0)]),
        lambda b: b[0] - 125),
    Pid(0x63, "Engine reference torque", "Nm", 2, lambda d: u16(d["ref_torque_nm"]), lambda b: _w(b)),
    Pid(0x65, "Auxiliary input / output status", "", 2, lambda d: bytes(d["aux_io"]), lambda b: (b[0], b[1])),
    Pid(0x8E, "Engine friction torque", "%", 1, lambda d: bytes([u8(d["fric_torque_pct"] + 125.0)]),
        lambda b: b[0] - 125),
    # Diesel (DESIGN §17.6)
    Pid(0x23, "Fuel rail gauge pressure", "kPa", 2, lambda d: u16(d["rail_kpa"] / 10.0), lambda b: _w(b) * 10),
    Pid(0x2C, "Commanded EGR", "%", 1, lambda d: pct8(d["egr_cmd"]), lambda b: b[0] * 100 / 255),
    Pid(0x2D, "EGR error", "%", 1, lambda d: trim8(d["egr_err"]), lambda b: (b[0] - 128) * 100 / 128),
    Pid(0x5D, "Fuel injection timing", "°", 2, lambda d: u16((d["soi"] + 210.0) * 128.0),
        lambda b: _w(b) / 128 - 210),
    Pid(0x69, "Commanded / actual EGR, EGR error", "%", 7, _enc_69,
        lambda b: (b[1] * 100 / 255, b[2] * 100 / 255, (b[3] - 128) * 100 / 128)),
    Pid(0x6A, "Commanded / relative intake air flow (throttle)", "%", 5,
        lambda d: bytes([0x03]) + pct8(d["intake_cmd"]) + pct8(d["intake_act"]) + b"\x00\x00",
        lambda b: (b[1] * 100 / 255, b[2] * 100 / 255)),
    Pid(0x6B, "EGR temperature", "°C", 5, lambda d: bytes([0x01]) + temp8(d["egr_temp"]) + b"\x00\x00\x00",
        lambda b: b[1] - 40),
    Pid(0x6D, "Fuel pressure control (commanded, actual, fuel temp)", "kPa,kPa,°C", 11, _enc_6d,
        lambda b: (_w(b[1:3]) * 10, _w(b[3:5]) * 10, b[5] - 40)),
    Pid(0x70, "Boost pressure control (commanded, actual)", "kPa", 9, _enc_70,
        lambda b: (_w(b[1:3]) / 32, _w(b[3:5]) / 32)),
    Pid(0x71, "VGT control (commanded, actual)", "%", 5, _enc_71, lambda b: (b[1] * 100 / 255, b[2] * 100 / 255)),
    Pid(0x75, "Turbocharger A temperatures", "°C", 7, _enc_75,
        lambda b: (b[1] - 40, b[2] - 40, _t16(b[3:5]), _t16(b[5:7]))),
    Pid(0x77, "Charge air cooler temperature", "°C", 5, lambda d: bytes([0x01]) + temp8(d["charge_c"]) + b"\x00" * 3,
        lambda b: b[1] - 40),
    Pid(0x78, "Exhaust gas temperature bank 1 (S1-S3)", "°C", 9, _enc_78,
        lambda b: (_t16(b[1:3]), _t16(b[3:5]), _t16(b[5:7]))),
    Pid(0x7A, "DPF bank 1 (differential, inlet, outlet)", "kPa", 7, _enc_7a,
        lambda b: (int.from_bytes(b[1:3], "big", signed=True) / 100, _w(b[3:5]) / 100, _w(b[5:7]) / 100)),
    Pid(0x7C, "DPF temperature bank 1 (inlet, outlet)", "°C", 9,
        lambda d: bytes([0x03]) + t16(d["dpf_in_c"]) + t16(d["dpf_out_c"]) + b"\x00" * 4,
        lambda b: (_t16(b[1:3]), _t16(b[3:5]))),
    Pid(0x87, "Intake manifold absolute pressure (wide range)", "kPa", 5,
        lambda d: bytes([0x01]) + u16(d["boost"] * 32.0) + b"\x00\x00", lambda b: _w(b[1:3]) / 32),
    Pid(0x8B, "Diesel aftertreatment status", "", 7, _enc_8b,
        lambda b: (bool(b[1] & 0x01), b[2] * 100 / 255, _w(b[5:7]))),
    Pid(0xA2, "Cylinder fuel rate", "mg/stroke", 2, lambda d: u16(d["q_mg"] * 32.0), lambda b: _w(b) / 32),
    Pid(0xA4, "Transmission actual gear", "gear,ratio", 4,
        lambda d: bytes([0x02, (d["gear"] & 0x0F) << 4]) + u16(d["gear_ratio"] * 1000.0),
        lambda b: (b[1] >> 4, _w(b[2:4]) / 1000)),
]

MODE01: dict[int, Pid] = {p.pid: p for p in _DEFS}
# Only a diesel ECM answers these (its obd_values carry the data); the petrol ECM's default list leaves them out
# Answered by another module than the ECM: the TCM's gear, the hybrid battery module's pack life
MODULE_ONLY_PIDS = frozenset({0xA4, 0x5B})
DIESEL_ONLY_PIDS = frozenset({0x23, 0x2C, 0x2D, 0x5D, 0x69, 0x6A, 0x6B, 0x6D, 0x70, 0x71, 0x75, 0x77, 0x78, 0x7A,
                              0x7C, 0x87, 0x8B, 0xA2})
SUPPORT_PIDS = (0x00, 0x20, 0x40, 0x60, 0x80, 0xA0, 0xC0, 0xE0)


def support_bitmap(supported: set[int], base: int) -> bytes:
    """4-byte bitmap for PIDs base+1 .. base+0x20; the last bit flags the next range."""
    bits = 0
    for n in range(1, 33):
        pid = base + n
        if n == 32:
            hit = any(p > base + 0x20 for p in supported)
        else:
            hit = pid in supported
        if hit:
            bits |= 1 << (32 - n)
    return bits.to_bytes(4, "big")


def active_support_pids(supported: set[int]) -> set[int]:
    """Support PIDs the ECU answers: 0x00 always, the next one only if anything lies beyond it."""
    out = {0x00}
    for base in SUPPORT_PIDS[1:]:
        if any(p > base for p in supported):
            out.add(base)
    return out


def decode_bitmap(data: bytes, base: int) -> set[int]:
    bits = int.from_bytes(data[:4], "big")
    return {base + n for n in range(1, 33) if bits & (1 << (32 - n))}
