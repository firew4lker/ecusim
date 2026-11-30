#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Render the engine sound of a scripted scenario to a WAV file (no audio device needed).

    python3 tools/render_engine_sound.py out/start_rev.wav
    python3 tools/render_engine_sound.py out/misfire.wav --fault coil:3
    python3 tools/render_engine_sound.py out/knock.wav --fault bad_fuel --scenario pull
    python3 tools/render_engine_sound.py out/sport.wav --profile sport
"""

from __future__ import annotations

import argparse
import sys
import wave
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from ecusim.faults.manager import FaultSetting  # noqa: E402
from ecusim.sim import Simulator  # noqa: E402
from ecusim.sound.synth import EngineSound  # noqa: E402

SR = 44100


def script(name: str):
    """(time_s, pedal, key) breakpoints; the pedal is held until the next one."""
    if name == "pull":  # warm idle, then hard blips that load the engine
        return [(0, 0.0, "start"), (1.2, 0.0, "on"), (4, 0.6, "on"), (5.2, 0.0, "on"), (8, 1.0, "on"),
                (9.0, 0.0, "on"), (13, 0.0, "on")]
    if name == "idle":
        return [(0, 0.0, "start"), (1.2, 0.0, "on"), (12, 0.0, "on")]
    # like a typical "start and rev" recording: crank, settle, a series of blips, idle
    return [(0, 0.0, "on"), (1.5, 0.0, "start"), (2.6, 0.0, "on"), (5, 0.35, "on"), (5.5, 0.0, "on"),
            (7, 0.55, "on"), (7.6, 0.0, "on"), (9.5, 0.45, "on"), (10.1, 0.0, "on"), (12, 0.8, "on"),
            (12.6, 0.0, "on"), (14, 0.35, "on"), (14.8, 0.0, "on"), (20, 0.0, "on")]


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("out", type=Path)
    ap.add_argument("--scenario", choices=["rev", "pull", "idle"], default="rev")
    ap.add_argument("--fault", action="append", default=[], help="fault key, optionally :cylinder (e.g. coil:3)")
    ap.add_argument("--cold", action="store_true", help="cold engine (default warm)")
    ap.add_argument("--volume", type=float, default=1.0)
    ap.add_argument("--profile", choices=["stock", "sport"], default="stock", help="sound type (default stock)")
    args = ap.parse_args()

    sim = Simulator(ambient_c=20.0, seed=3)
    if not args.cold:
        sim.plant.set_warm()
        sim.sensors = type(sim.sensors)(sim.rng)
    for f in args.fault:
        key, _, cyl = f.partition(":")
        sim.faults.set(FaultSetting(key, cylinder=int(cyl) if cyl else 1))
    synth = EngineSound(SR, profile=args.profile)
    steps = script(args.scenario)
    n_per = int(SR * sim.dt)
    chunks = []
    t_end = steps[-1][0]
    i = 0
    while sim.t < t_end:
        while i + 1 < len(steps) and sim.t >= steps[i + 1][0]:
            i += 1
        _, pedal, key = steps[i]
        sim.driver.pedal = pedal
        sim.driver.key = key
        sim.step()
        chunks.append(synth.render(n_per, sim.snapshot()))
    audio = EngineSound.master(np.concatenate(chunks), args.volume)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    with wave.open(str(args.out), "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(SR)
        w.writeframes((audio * 32767).astype("<i2").tobytes())
    print(f"wrote {args.out} ({len(audio) / SR:.1f} s)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
