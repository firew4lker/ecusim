# SPDX-License-Identifier: GPL-3.0-or-later
"""Engine sound synthesizer (DESIGN §9.5). Pure numpy: simulation state in, audio samples out.

Every cylinder firing is an event, placed sample-accurately from the crank angle in the firing order
1-3-4-2. A firing cylinder excites the exhaust with a strength that follows its charge, combustion
efficiency and compression; a cylinder that does not fire (misfire, fuel cut, cranking) only "breathes"
(a soft pumping puff). So a misfire is heard as a missing beat in the rhythm, exactly where it happens.

Layered on top, each following the simulation:
- intake / mechanical roar growing with air flow and engine speed;
- knock: a metallic ping (~6.7 kHz, the bore's first ringing mode) on knocking firings;
- exhaust leak before the catalyst: a sharp tick on every firing;
- vacuum leak / PCV hose: a hiss growing with the leak flow;
- starter motor whine and gear noise while cranking; fuel-pump prime buzz at key-on; cooling-fan whoosh.

Two sound types (``PROFILES``): "stock", with a silencer that filters everything leaving the tailpipe (low
pass with a chamber resonance), and "sport", a straight pipe. Knock (from the engine block) and an exhaust leak
before the catalyst (escaping before the silencer) are never muffled, so on the stock car they stand out.
"""

from __future__ import annotations

import math

import numpy as np

FIRING_ORDER = (0, 2, 3, 1)  # cylinders 1-3-4-2

PROFILES = {
    # silencer: low pass at muffler_hz with a chamber resonance; quieter, rounder intake roar
    "stock": {"muffler_hz": 380.0, "chamber_hz": 105.0, "crack": 0.6, "roar": (120.0, 1100.0, 0.5), "gain": 0.85,
              "mech": 0.6, "ring": 0.4},
    # straight pipe: no silencer, bright combustion crack, full intake roar
    "sport": {"muffler_hz": None, "chamber_hz": None, "crack": 1.0, "roar": (250.0, 3000.0, 1.0), "gain": 1.0,
              "mech": 0.0, "ring": 1.0},
}
PROFILE_NAMES = {"stock": "Stock (silencer)", "sport": "Sport (straight pipe)"}
_TWO_PI = 2.0 * math.pi


def _damped(sr: int, n: int, parts) -> np.ndarray:
    """Sum of decaying sinusoids: parts = [(freq_hz, tau_s, amplitude), ...]."""
    t = np.arange(n) / sr
    out = np.zeros(n)
    for f, tau, a in parts:
        out += a * np.exp(-t / tau) * np.sin(_TWO_PI * f * t)
    return out


def _shaped_noise(rng: np.random.Generator, n: int, sr: int, lo: float, hi: float, tilt: float = 0.0) -> np.ndarray:
    """White noise band-limited to lo..hi Hz (soft edges) by FFT shaping, unit RMS."""
    spec = np.fft.rfft(rng.standard_normal(n))
    f = np.fft.rfftfreq(n, 1.0 / sr)
    shape = 1.0 / (1.0 + (lo / np.maximum(f, 1.0)) ** 4) / (1.0 + (f / hi) ** 4)
    if tilt:
        shape *= (np.maximum(f, 20.0) / 1000.0) ** tilt
    out = np.fft.irfft(spec * shape, n)
    rms = np.sqrt(np.mean(out ** 2))
    return out / rms if rms > 0 else out


def _muffle(ir: np.ndarray, sr: int, fc: float, chamber_hz: float) -> np.ndarray:
    """What a silencer does to a pressure pulse: steep low pass, and a chamber resonance that adds a soft boom."""
    n = len(ir)
    f = np.fft.rfftfreq(2 * n, 1.0 / sr)
    h = 1.0 / (1.0 + (f / fc) ** 4) * (1.0 + 1.2 * np.exp(-(((f - chamber_hz) / 35.0) ** 2)))
    return np.fft.irfft(np.fft.rfft(ir, 2 * n) * h, 2 * n)[:n]


class EngineSound:
    """Call ``render(n, state)`` with consecutive blocks; ``state`` is ``Simulator.snapshot()``."""

    def __init__(self, sr: int = 44100, seed: int = 1, profile: str = "stock"):
        self.sr = sr
        self.profile = profile if profile in PROFILES else "stock"
        prof = PROFILES[self.profile]
        self._roar_band = prof["roar"]
        self._gain = prof["gain"]
        self._mech = prof["mech"]
        self.rng = np.random.default_rng(seed)
        r = self.rng
        n_ir = int(0.09 * sr)
        # Exhaust "body": the pipe resonances a pressure pulse rings. A silencer damps them ("ring" < 1), so each
        # beat dies away before the next and a missing one leaves a real gap.
        rg = prof["ring"]
        self.ir_body = _damped(sr, n_ir, [(68, 0.040 * rg, 0.45), (135, 0.030 * rg, 0.55), (240, 0.022 * rg, 0.6),
                                          (410, 0.007 * rg, 0.55), (720, 0.004, 0.45), (1250, 0.0025, 0.35),
                                          (2100, 0.0015, 0.25)])
        self.ir_body /= np.abs(self.ir_body).max()
        # Combustion "crack": a short bright burst, louder and sharper with load. The same waveform every firing
        # (two close variants mixed at random), as a real exhaust pulse repeats: its upper harmonics then form
        # lines that slide with engine speed instead of smearing into plain noise.
        t = np.arange(n_ir) / sr
        self.ir_crack = _shaped_noise(r, n_ir, sr, 600, 4500, 0.3) * np.exp(-t / 0.006)
        self.ir_crack /= np.abs(self.ir_crack).max()
        self.ir_crack2 = _shaped_noise(r, n_ir, sr, 600, 4500, 0.3) * np.exp(-t / 0.006)
        self.ir_crack2 /= np.abs(self.ir_crack2).max()
        # Pumping puff of a cylinder that does not burn: soft, dull
        self.ir_puff = _shaped_noise(r, n_ir, sr, 60, 600) * np.exp(-t / 0.012)
        self.ir_puff /= np.abs(self.ir_puff).max()
        self.ir_crack *= prof["crack"]
        self.ir_crack2 *= prof["crack"]
        if prof["muffler_hz"]:
            for name in ("ir_body", "ir_crack", "ir_crack2", "ir_puff"):
                setattr(self, name, _muffle(getattr(self, name), sr, prof["muffler_hz"], prof["chamber_hz"]))
        n_short = int(0.02 * sr)
        ts = np.arange(n_short) / sr
        self.ir_ping = np.exp(-ts / 0.0035) * np.sin(_TWO_PI * 6700 * ts) * (1 + 0.5 * np.sin(_TWO_PI * 13100 * ts))
        self.ir_tick = _shaped_noise(r, n_short, sr, 1800, 7000) * np.exp(-ts / 0.0012)
        self.ir_tick /= np.abs(self.ir_tick).max()
        # Diesel combustion knock: the sudden pressure rise of compression ignition rings the block (DESIGN §17.9)
        clat = _shaped_noise(r, n_short, sr, 1200, 6000) * np.exp(-ts / 0.0018)
        clat += 0.6 * np.exp(-ts / 0.003) * np.sin(_TWO_PI * 2300 * ts)
        self.ir_clatter = clat / np.abs(clat).max()
        self._whistle_ph = 0.0
        self._motor_ph = 0.0
        self._avas_ph = [0.0, 0.0]
        self._tail = np.zeros(n_ir)  # overlap from events that ring past the block
        self._phase = 0.0  # fraction of the current firing slot (4 slots per cycle, 2 per revolution)
        self._rate = 1.0  # crank speed in this slot relative to the mean: < 1 after a cylinder failed to fire
        self.last_events: list = []
        self._rpm = 0.0
        self._slot = 0
        self._starter_ph = 0.0
        self._pump_ph = 0.0
        self._cam_ph = 0.0
        self._pulse = 0.0  # intake pulsation envelope carried between blocks
        self._amp_avg = 0.0
        self._sm: dict[str, float] = {}  # smoothed levels

    # ------------------------------------------------------------------ helpers
    def _smooth(self, key: str, target: float, n: int, tau: float = 0.05) -> tuple[float, float]:
        """(start, end) of a value glided towards ``target`` over the block."""
        a = self._sm.get(key, target)
        b = a + (target - a) * (1.0 - math.exp(-n / self.sr / tau))
        self._sm[key] = b
        return a, b

    def _noise(self, n: int, lo: float, hi: float, tilt: float = 0.0) -> np.ndarray:
        return _shaped_noise(self.rng, n, self.sr, lo, hi, tilt)

    # ------------------------------------------------------------------ render
    def render(self, n: int, s: dict) -> np.ndarray:
        sr = self.sr
        out = np.zeros(n + len(self._tail))
        out[: len(self._tail)] += self._tail

        rpm1 = max(0.0, float(s.get("rpm", 0.0)))
        rpm0 = self._rpm
        self._rpm = rpm1
        rpm = np.linspace(rpm0, rpm1, n, endpoint=False)
        load = min(1.3, max(0.0, float(s.get("calc_load_pct", 0.0)) / 100.0))
        level = (max(rpm1, 1.0) / 800.0) ** 0.9  # exhaust sound power grows with gas flow

        # ---- firing events, sample-accurate. 4-cylinder four-stroke: rpm/30 firings per second. Without its power
        # stroke the crank slows, so the firing after a missing one comes late: the uneven "putt-putt-putt — pah"
        # of a misfiring engine. The effect is large at idle and fades with speed (more inertia per stroke).
        inc = rpm / 30.0 / sr
        knock = float(s.get("knock_int", 0.0))
        exh_leak = float(s.get("exh_leak", 0.0))
        diesel = bool(s.get("diesel"))
        clatter = float(s.get("clatter", 0.0)) if diesel else 0.0
        strengths = [float(s.get(f"cyl_strength_{i + 1}", 0.0)) for i in range(4)]
        mean_strength = max(sum(strengths) / 4.0, 1e-6)
        stumble = min(0.15, 0.10 * (750.0 / max(rpm1, 300.0)) ** 1.5)
        events = []
        i0 = 0
        while i0 < n:
            cum = self._phase + np.cumsum(inc[i0:] * self._rate)
            j = int(np.searchsorted(cum, 1.0))
            if j >= len(cum):
                self._phase = float(cum[-1]) if len(cum) else self._phase
                break
            idx = i0 + j
            self._phase = float(cum[j]) - 1.0
            cyl = FIRING_ORDER[self._slot % 4]
            self._slot += 1
            strength = strengths[cyl]
            misfire = float(s.get(f"cyl_misfire_{cyl + 1}", 0.0))
            fired = strength > 0.01 and self.rng.random() >= misfire
            missing = 1.0 if not fired else max(0.0, 1.0 - strength / mean_strength)
            self._rate = 1.0 - stumble * missing if rpm[idx] > 200.0 else 1.0
            events.append((idx, cyl, strength, fired))
            i0 = idx + 1
        self.last_events = events  # (sample, cylinder, strength, fired) of this block, for analysis and tests
        fired_amps: list[tuple[int, float]] = []
        for idx, cyl, strength, fired in events:
            seg = out[idx: idx + len(self.ir_body)]
            m = len(seg)
            if fired:
                a = strength * level * (1.0 + self.rng.normal(0.0, 0.06))
                bright = 0.25 + 1.4 * min(strength, 1.2)
                mix = 0.15 * self.rng.random()
                crack = (1.0 - mix) * self.ir_crack[:m] + mix * self.ir_crack2[:m]
                seg += self._gain * a * (self.ir_body[:m] + bright * 0.5 * crack)
                fired_amps.append((idx, a))
                if knock > 0.05 and self.rng.random() < min(1.0, knock / 2.5):
                    k = min(len(self.ir_ping), m)
                    seg[:k] += 0.5 * a * min(1.0, knock / 3.0) * self.ir_ping[:k]
                if exh_leak > 0.0:
                    k = min(len(self.ir_tick), m)
                    seg[:k] += a * min(1.0, exh_leak * 6.0) * 1.8 * self.ir_tick[:k]
                if clatter > 0.0:
                    k = min(len(self.ir_clatter), m)
                    seg[:k] += self._gain * level * 0.35 * clatter * (0.8 + 0.4 * self.rng.random()) \
                        * self.ir_clatter[:k]
            elif rpm[idx] > 30.0:  # rotating but not burning: compression / pumping puff
                seg += self._gain * 0.035 * level * self.ir_puff[:m]

        block, self._tail = out[:n], out[n:].copy()

        # Intake pulsation: each firing's intake stroke gives a burst (~12 ms) relative to the recent mean firing,
        # carried across blocks. A missing firing leaves a quiet gap in the roar too.
        decay = np.exp(-np.arange(n) / (0.012 * sr))
        pulse = self._pulse * decay
        for idx, a in fired_amps:
            self._amp_avg += 0.1 * (a - self._amp_avg)
            pulse[idx:] += a / max(self._amp_avg, 1e-6) * decay[: n - idx]
        self._pulse = float(pulse[-1]) * math.exp(-1.0 / (0.012 * sr))

        # ---- intake and mechanical roar, pulsing with the firings
        flow = max(0.0, float(s.get("maf_true_gps", s.get("maf_gps", 0.0))))
        turning = rpm1 > 30.0
        r0, r1 = self._smooth("roar", (0.004 * flow + 0.00002 * rpm1) if turning else 0.0, n, 0.08)
        if r1 > 1e-5 or r0 > 1e-5:
            amp = np.linspace(r0, r1, n) * (0.15 + 0.85 * np.minimum(pulse, 1.5))
            lo, hi, g = self._roar_band
            block += g * amp * self._noise(n, lo, hi, 0.2)

        # ---- the engine itself: valvetrain ticking at camshaft speed, injectors, belt and alternator whirr.
        # Quiet; on the silenced car it is what carries the "top end" of the sound.
        m0, m1 = self._smooth("mech", self._mech * 0.00003 * rpm1 if turning else 0.0, n, 0.08)
        if m1 > 1e-6 or m0 > 1e-6:
            cam = self._cam_ph + np.cumsum(rpm / 60.0 / 2.0 * 8.0 / sr)  # 8 intake + 8 exhaust valves: 8 lifts/cam rev
            self._cam_ph = float(cam[-1] % 1.0)
            ticks = np.exp(-(cam % 1.0) / 0.08)  # a short click each valve opening
            block += np.linspace(m0, m1, n) * (0.5 + ticks) * self._noise(n, 1500, 6500)

        # ---- diesel turbo whistle: rises with shaft speed, louder with boost flow
        tk = float(s.get("turbo_krpm", 0.0)) if diesel else 0.0
        w0, w1 = self._smooth("whistle", 0.006 * min(1.0, (tk / 200.0) ** 2) * min(1.0, flow / 60.0), n, 0.15)
        if w1 > 1e-6 or w0 > 1e-6:
            f = 1500.0 + 30.0 * tk
            phs = self._whistle_ph + np.arange(1, n + 1) * (f / sr)
            self._whistle_ph = float(phs[-1] % 1.0)
            block += np.linspace(w0, w1, n) * (np.sin(_TWO_PI * phs) + 0.3 * self._noise(n, f * 0.8, f * 1.2))

        # ---- hybrid: the traction motor's electrical whine (pole frequency, louder with torque), and the
        # pedestrian warning sound (AVAS) at walking speeds while READY in gear
        if s.get("hybrid"):
            mrpm = abs(float(s.get("mg2_rpm", 0.0)))
            mt = abs(float(s.get("mg2_nm", 0.0)))
            m0, m1w = self._smooth("motor", 0.004 * min(1.0, mt / 120.0) * min(1.0, mrpm / 600.0), n, 0.1)
            if m1w > 1e-6 or m0 > 1e-6:
                f = mrpm / 60.0 * 4.0  # four pole pairs
                phs = self._motor_ph + np.arange(1, n + 1) * (f / sr)
                self._motor_ph = float(phs[-1] % 1.0)
                block += np.linspace(m0, m1w, n) * (np.sin(_TWO_PI * phs) + 0.4 * np.sin(_TWO_PI * 3 * phs))
            kmh = abs(float(s.get("kmh", 0.0)))
            moving_sel = s.get("ready") and int(s.get("hyb_selector", 0)) in (1, 3, 4)  # R, D, B
            a0, a1 = self._smooth("avas", 0.004 * max(0.0, 1.0 - kmh / 20.0) if moving_sel else 0.0, n, 0.3)
            if a1 > 1e-6 or a0 > 1e-6:
                tone = np.zeros(n)
                for j, base in enumerate((420.0, 630.0)):
                    f = base * (1.0 + kmh / 40.0)  # the pitch rises with speed so people can hear it approach
                    phs = self._avas_ph[j] + np.arange(1, n + 1) * (f / sr)
                    self._avas_ph[j] = float(phs[-1] % 1.0)
                    tone += np.sin(_TWO_PI * phs)
                block += np.linspace(a0, a1, n) * 0.5 * tone

        # ---- vacuum leak hiss (flow through the hole)
        h0, h1 = self._smooth("hiss", 0.05 * math.sqrt(max(0.0, float(s.get("leak_gps", 0.0)))), n, 0.1)
        if h1 > 1e-5 or h0 > 1e-5:
            block += np.linspace(h0, h1, n) * self._noise(n, 3000, 9000)

        # ---- starter motor: armature whine (~11x crank speed through the pinion) and gear noise
        st0, st1 = self._smooth("starter", 0.09 if s.get("starter", 0.0) else 0.0, n, 0.03)
        if st1 > 1e-4 or st0 > 1e-4:
            f = max(rpm1, 60.0) * 11.0 / 60.0
            phs = self._starter_ph + np.cumsum(np.full(n, f / sr))
            self._starter_ph = float(phs[-1] % 1.0)
            whine = np.sin(_TWO_PI * phs) + 0.5 * np.sin(_TWO_PI * 2 * phs) + 0.35 * np.sin(_TWO_PI * 9 * phs)
            block += np.linspace(st0, st1, n) * (0.6 * whine + 0.5 * self._noise(n, 500, 4000))

        # ---- fuel pump prime: a quiet buzz, heard at key-on before the engine runs
        pump_alone = s.get("fuel_pump", 0.0) and rpm1 < 50.0
        p0, p1 = self._smooth("pump", 0.012 if pump_alone else 0.0, n, 0.02)
        if p1 > 1e-5 or p0 > 1e-5:
            phs = self._pump_ph + np.arange(1, n + 1) * (310.0 / sr)
            self._pump_ph = float(phs[-1] % 1.0)
            hum = np.sin(_TWO_PI * phs) + 0.25 * np.sin(_TWO_PI * 3 * phs)
            block += np.linspace(p0, p1, n) * (0.5 * hum + 0.4 * self._noise(n, 300, 3000))

        # ---- cooling fan
        fan = float(s.get("fan", 0.0))
        f0, f1 = self._smooth("fan", (0.0, 0.012, 0.025)[int(min(max(fan, 0), 2))], n, 0.6)
        if f1 > 1e-5 or f0 > 1e-5:
            block += np.linspace(f0, f1, n) * self._noise(n, 120, 1500, -0.5)

        self._sm["load"] = load
        return block

    @staticmethod
    def master(x: np.ndarray, volume: float) -> np.ndarray:
        """Volume and a soft limiter, to float32 in -1..1."""
        return np.tanh(x * 0.35 * volume).astype(np.float32)
