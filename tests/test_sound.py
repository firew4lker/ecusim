# SPDX-License-Identifier: GPL-3.0-or-later
"""Engine sound (DESIGN §9.5): the synthesizer follows the simulation and faults are audible."""

import numpy as np
import pytest

from ecusim.sound.synth import FIRING_ORDER, EngineSound

SR = 44100


def state(rpm=800.0, strength=0.3, misfire=(0, 0, 0, 0), **extra):
    s = {"rpm": rpm, "calc_load_pct": 25.0, "maf_true_gps": 2.5}
    for i in range(4):
        s[f"cyl_strength_{i + 1}"] = strength
        s[f"cyl_misfire_{i + 1}"] = misfire[i]
    s.update(extra)
    return s


def render(seconds, s, seed=1):
    syn = EngineSound(SR, seed)
    blocks = [syn.render(441, s) for _ in range(int(seconds * 100))]
    return np.concatenate(blocks)


def band_db(x, lo, hi):
    spec = np.abs(np.fft.rfft(x)) ** 2
    f = np.fft.rfftfreq(len(x), 1 / SR)
    return 10 * np.log10(spec[(f >= lo) & (f < hi)].sum() + 1e-12)


def slot_peaks(x, rpm):
    """Peak level of each firing slot after the first second (the synth's rpm glide settles)."""
    hop = SR * 30.0 / rpm
    start = SR
    n = int((len(x) - start) / hop) - 1
    return np.array([np.abs(x[int(start + i * hop): int(start + (i + 1) * hop)]).max() for i in range(n)])


def test_silent_when_stopped():
    x = render(0.5, state(rpm=0.0, strength=0.0))  # key on, engine stopped, pump off: nothing turns
    assert np.abs(x).max() < 1e-6
    fan = render(1, state(rpm=0.0, strength=0.0, fan=2.0))[SR // 2:]  # hot engine just stopped: fan runs on
    assert np.sqrt(np.mean(fan ** 2)) > 0.005


def test_firing_rate_follows_rpm():
    syn = EngineSound(SR)
    s = state(rpm=1800.0)
    syn.render(441, s)  # glide from 0
    slot0 = syn._slot
    for _ in range(200):  # 2 s
        syn.render(441, s)
    assert syn._slot - slot0 == pytest.approx(1800 / 30 * 2, abs=1)  # 4-cyl: rpm/30 firings per second


def test_dead_cylinder_is_a_missing_beat():
    rpm = 750.0
    healthy = slot_peaks(render(3, state(rpm)), rpm)
    dead = slot_peaks(render(3, state(rpm, misfire=(0, 0, 1.0, 0))), rpm)
    assert (healthy < 0.5 * np.median(healthy)).sum() == 0
    weak = dead < 0.5 * np.median(dead)
    assert 0.15 < weak.mean() < 0.35  # one firing in four
    assert len(FIRING_ORDER) == 4


def test_random_misfire_drops_some_beats():
    rpm = 750.0
    x = slot_peaks(render(4, state(rpm, misfire=(0.1,) * 4)), rpm)
    weak = (x < 0.5 * np.median(x)).mean()
    assert 0.03 < weak < 0.2


def test_louder_and_brighter_with_load_and_speed():
    idle = render(1.5, state(800.0, 0.23))[SR // 2:]
    revs = render(1.5, state(4500.0, 0.9, maf_true_gps=40.0))[SR // 2:]
    gain = 20 * np.log10(np.sqrt(np.mean(revs ** 2)) / np.sqrt(np.mean(idle ** 2)))
    assert 15 < gain < 35


@pytest.mark.parametrize("rpm,strength,extra,lo,hi,min_db", [
    (2500.0, 0.8, {"knock_int": 3.0}, 6300, 7100, 6),  # metallic ping under load
    (760.0, 0.23, {"leak_gps": 1.0}, 3000, 9000, 6),  # vacuum leak hiss at idle
    (760.0, 0.23, {"exh_leak": 0.1}, 4500, 8000, 4),  # exhaust leak tick at idle
    (760.0, 0.23, {"fan": 2.0}, 300, 1500, 1),  # cooling fan heard over the idle
])
def test_audible_faults(rpm, strength, extra, lo, hi, min_db):
    base = render(2, state(rpm, strength))[SR:]
    fault = render(2, state(rpm, strength, **extra))[SR:]
    assert band_db(fault, lo, hi) - band_db(base, lo, hi) > min_db


def test_starter_and_fuel_pump():
    crank = render(1, state(250.0, 0.0, starter=1.0, maf_true_gps=0.5))[SR // 2:]
    assert np.sqrt(np.mean(crank ** 2)) > 0.01
    prime = render(1, state(0.0, 0.0, fuel_pump=1.0, maf_true_gps=0.0))[SR // 2:]
    assert 0.001 < np.sqrt(np.mean(prime ** 2)) < 0.02


def test_master_is_bounded():
    x = EngineSound.master(np.array([-100.0, 0.0, 100.0]), 1.0)
    assert x.dtype == np.float32 and np.abs(x).max() <= 1.0 and x[1] == 0.0
    assert EngineSound.master(np.ones(3), 0.0).max() == 0.0


def test_follows_a_real_simulation():
    from ecusim.faults.manager import FaultSetting
    from ecusim.sim import Simulator

    sim = Simulator(ambient_c=20.0, seed=3)
    sim.plant.set_warm()
    sim.sensors = type(sim.sensors)(sim.rng)
    sim.faults.set(FaultSetting("coil", cylinder=2))
    sim.start_engine()
    for _ in range(300):
        sim.step()
    s = sim.snapshot()
    assert s["cyl_strength_2"] == 0.0 and s["cyl_misfire_2"] == 1.0
    assert min(s[f"cyl_strength_{i}"] for i in (1, 3, 4)) > 0.1
    syn = EngineSound(SR)
    out = []
    for _ in range(150):
        sim.step()
        out.append(syn.render(441, sim.snapshot()))
    x = np.concatenate(out)
    assert np.isfinite(x).all() and np.abs(x).max() > 0.01
