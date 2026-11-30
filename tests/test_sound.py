# SPDX-License-Identifier: GPL-3.0-or-later
"""Engine sound (DESIGN §9.5): the synthesizer follows the simulation and faults are audible."""

import numpy as np
import pytest

from ecusim.sound.synth import FIRING_ORDER, PROFILES, EngineSound

SR = 44100


def state(rpm=800.0, strength=0.3, misfire=(0, 0, 0, 0), **extra):
    s = {"rpm": rpm, "calc_load_pct": 25.0, "maf_true_gps": 2.5}
    for i in range(4):
        s[f"cyl_strength_{i + 1}"] = strength
        s[f"cyl_misfire_{i + 1}"] = misfire[i]
    s.update(extra)
    return s


def render(seconds, s, seed=1, profile="stock"):
    syn = EngineSound(SR, seed, profile)
    blocks = [syn.render(441, s) for _ in range(int(seconds * 100))]
    return np.concatenate(blocks)


def band_db(x, lo, hi):
    spec = np.abs(np.fft.rfft(x)) ** 2
    f = np.fft.rfftfreq(len(x), 1 / SR)
    return 10 * np.log10(spec[(f >= lo) & (f < hi)].sum() + 1e-12)


def slot_energy(x, rpm):
    """RMS of each firing slot after the first second (the synth's rpm glide settles). Energy, not peaks: the
    silencer rounds off each beat's attack, but the ear still follows the loudness of every beat."""
    hop = SR * 30.0 / rpm
    start = SR
    n = int((len(x) - start) / hop) - 1
    return np.array([np.sqrt(np.mean(x[int(start + i * hop): int(start + (i + 1) * hop)] ** 2)) for i in range(n)])


def weak_share(x, rpm):
    e = slot_energy(x, rpm)
    return (e < 0.6 * np.median(e)).mean()


def lope_db(x, rpm):
    """Loudness pulsing once per engine cycle (4 firings), relative to the firing beat: a dead cylinder."""
    env = np.convolve(np.abs(x[SR:]), np.ones(SR // 200) / (SR // 200), "same")
    spec = np.abs(np.fft.rfft(env - env.mean()))
    f = np.fft.rfftfreq(len(env), 1 / SR)

    def at(f0):
        return spec[(f > f0 * 0.95) & (f < f0 * 1.05)].max()

    return 20 * np.log10(at(rpm / 120.0) / at(rpm / 30.0))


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


@pytest.mark.parametrize("profile", list(PROFILES))
def test_dead_cylinder_is_a_missing_beat(profile):
    rpm = 750.0
    healthy = render(4, state(rpm), profile=profile)
    dead = render(4, state(rpm, misfire=(0, 0, 1.0, 0)), profile=profile)
    assert weak_share(healthy, rpm) == 0.0
    assert 0.15 < weak_share(dead, rpm) < 0.35  # one firing in four
    assert lope_db(dead, rpm) - lope_db(healthy, rpm) > 15  # the engine "lopes" once per cycle
    assert len(FIRING_ORDER) == 4


@pytest.mark.parametrize("profile", list(PROFILES))
def test_random_misfire_drops_some_beats(profile):
    rpm = 750.0
    assert 0.04 < weak_share(render(4, state(rpm, misfire=(0.1,) * 4), profile=profile), rpm) < 0.25


def test_louder_and_brighter_with_load_and_speed():
    idle = render(1.5, state(800.0, 0.23))[SR // 2:]
    revs = render(1.5, state(4500.0, 0.9, maf_true_gps=40.0))[SR // 2:]
    gain = 20 * np.log10(np.sqrt(np.mean(revs ** 2)) / np.sqrt(np.mean(idle ** 2)))
    assert 15 < gain < 35


@pytest.mark.parametrize("profile", list(PROFILES))
@pytest.mark.parametrize("rpm,strength,extra,lo,hi,min_db", [
    (2500.0, 0.8, {"knock_int": 3.0}, 6300, 7100, 6),  # metallic ping under load
    (760.0, 0.23, {"leak_gps": 1.0}, 3000, 9000, 6),  # vacuum leak hiss at idle
    (760.0, 0.23, {"exh_leak": 0.1}, 4500, 8000, 4),  # exhaust leak tick at idle
    (760.0, 0.23, {"fan": 2.0}, 300, 1500, 1),  # cooling fan heard over the idle
])
def test_audible_faults(rpm, strength, extra, lo, hi, min_db, profile):
    base = render(2, state(rpm, strength), profile=profile)[SR:]
    fault = render(2, state(rpm, strength, **extra), profile=profile)[SR:]
    assert band_db(fault, lo, hi) - band_db(base, lo, hi) > min_db


def test_starter_and_fuel_pump():
    crank = render(1, state(250.0, 0.0, starter=1.0, maf_true_gps=0.5))[SR // 2:]
    assert np.sqrt(np.mean(crank ** 2)) > 0.01
    prime = render(1, state(0.0, 0.0, fuel_pump=1.0, maf_true_gps=0.0))[SR // 2:]
    assert 0.001 < np.sqrt(np.mean(prime ** 2)) < 0.02


def test_stock_is_muffled_sport_is_not():
    def high_share(profile):
        x = render(2, state(3000.0, 0.7, maf_true_gps=25.0), profile=profile)[SR:]
        spec = np.abs(np.fft.rfft(x)) ** 2
        f = np.fft.rfftfreq(len(x), 1 / SR)
        return spec[f > 1000].sum() / spec.sum()

    assert high_share("stock") < 0.5 * high_share("sport")
    assert EngineSound(SR, profile="nonsense").profile == "stock"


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


def events_and_audio(profile, rpm, misfire, seconds=4):
    syn = EngineSound(SR, 1, profile)
    out, ev = [], []
    for b in range(seconds * 100):
        out.append(syn.render(441, state(rpm, misfire=misfire)))
        ev += [(b * 441 + i, c) for i, c, _, _ in syn.last_events]
    return np.concatenate(out), [e for e in ev if e[0] > SR]


@pytest.mark.parametrize("profile", list(PROFILES))
def test_dead_cylinder_leaves_a_clear_gap(profile):
    """At the dead cylinder's firing the sound must drop clearly (not be filled by ringing, puffs or noise)."""
    x, ev = events_and_audio(profile, 750.0, (0, 0, 1.0, 0))
    env = np.convolve(np.abs(x), np.ones(SR // 400) / (SR // 400), "same")
    level = {c: [] for c in range(4)}
    for (i, c), (i2, _) in zip(ev, ev[1:]):
        level[c].append(env[i:i2].mean())
    dead = np.mean(level[2])
    others = np.mean([np.mean(level[c]) for c in (0, 1, 3)])
    assert 20 * np.log10(dead / others) < -8.0


def test_crank_stumbles_after_a_missing_firing():
    """No power stroke: the crank slows and the next firing comes late, a lot at idle, little at speed."""
    def stretch(rpm):
        _, ev = events_and_audio("stock", rpm, (0, 0, 1.0, 0), seconds=3)
        gaps = {c: [] for c in range(4)}
        for (i, c), (i2, _) in zip(ev, ev[1:]):
            gaps[c].append(i2 - i)
        return np.mean(gaps[2]) / np.mean([np.mean(gaps[c]) for c in (0, 1, 3)]) - 1.0

    assert 0.07 < stretch(750.0) < 0.16
    assert stretch(3000.0) < 0.03
    _, ev = events_and_audio("stock", 750.0, (0, 0, 0, 0), seconds=2)
    gaps = np.diff([i for i, _ in ev])
    assert gaps.std() / gaps.mean() < 0.01  # a healthy engine fires evenly
