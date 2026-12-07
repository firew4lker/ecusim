# SPDX-License-Identifier: GPL-3.0-or-later
"""Sensor layer of the hybrid (DESIGN §18): the engine's sensors as on the petrol car, plus what the hybrid
control module and the battery module measure (motor resolvers and temperatures, pack voltage and current,
battery temperatures, module voltages, insulation, the 12 V supply, the charge port)."""

from __future__ import annotations

from ..core.signals import HybridReadings
from ..core.tables import lowpass_alpha
from . import transfer as tf
from .faults import OPEN, SHORT_GND, SHORT_V
from .sensors import Sensors

HYBRID_CHANNELS = ("batt_temp1", "batt_temp2", "batt_temp3", "batt_current")


class HybridSensors(Sensors):
    def __init__(self, rng):
        super().__init__(rng)
        self.hyb = HybridReadings()
        self._bt: list[float] | None = None
        self.current_sensor_offset = 0.0  # fault hook (A)

    def update_hybrid(self, dt: float, plant, drv) -> HybridReadings:
        g = self.rng.gauss
        h = self.hyb
        bat = plant.battery
        if self._bt is None:
            self._bt = [bat.temp_c] * 3
        h.mg1_ok = not plant.mg1.resolver_failed
        h.mg2_ok = not plant.mg2.resolver_failed
        h.mg1_rpm = plant.mg1.rpm if h.mg1_ok else 0.0
        h.mg2_rpm = plant.mg2.rpm if h.mg2_ok else 0.0
        h.mg1_temp_c = plant.mg1.temp_c
        h.mg2_temp_c = plant.mg2.temp_c
        h.inverter_temp_c = plant.inverter_temp_c
        h.batt_v_cells = bat.ocv() - bat.current * bat.resistance() + g(0.0, 0.2)
        h.batt_v = plant.bus_v + (g(0.0, 0.2) if plant.bus_v > 1.0 else 0.0)
        f = self.faults.get("batt_current")
        cur = bat.current + self.current_sensor_offset + g(0.0, 0.05)
        h.batt_a = 0.0 if f is not None and f.mode in (OPEN, SHORT_GND, SHORT_V) else self._sig("batt_current", cur, dt)
        temps, volts = [], []
        for i in range(3):
            self._bt[i] += (bat.temp_c + bat.temp_offset[i] - self._bt[i]) * lowpass_alpha(dt, 5.0)
            name = f"batt_temp{i + 1}"
            v = self._wire(name, tf.ntc_to_v(self._sig(name, self._bt[i], dt)))
            volts.append(v)
            temps.append(tf.v_to_ntc(v))
        h.batt_temp_v, h.batt_temp_c = volts, temps
        h.module_v = [bat.module_v(i) + g(0.0, 0.05) for i in range(bat.spec.modules)]
        h.insulation_kohm = bat.insulation_kohm
        h.hvil_ok = not bat.hvil_open
        h.precharged = bat.contactors
        h.dcdc_ok = not plant.dcdc_failed
        h.inv_pump_ok = not plant.inverter_pump_failed
        h.aux_v = plant.elec.bus_v
        h.fan_ok = not bat.fan_failed
        h.plug_state = plant.plug_state() if hasattr(plant, "plug_state") else "none"
        return h


__all__ = ["HybridSensors", "HYBRID_CHANNELS"]
