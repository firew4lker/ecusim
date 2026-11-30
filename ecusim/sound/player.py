# SPDX-License-Identifier: GPL-3.0-or-later
"""Live engine sound through Qt Multimedia (DESIGN §9.5).

A 10 ms timer keeps the audio device's buffer about 100 ms full with blocks rendered from the latest
simulation snapshot. Nothing here blocks: if no audio device (or no Qt Multimedia) is available the
player reports why and stays silent.
"""

from __future__ import annotations

from typing import Callable

from PySide6.QtCore import QObject, QTimer

from .synth import PROFILES, EngineSound

SR = 44100
BLOCK = SR // 100  # 10 ms
TARGET_S = 0.10  # audio queued ahead


def unavailable() -> str:
    """Why sound can't be played here, or "" if it can."""
    try:
        from PySide6.QtMultimedia import QMediaDevices
    except ImportError:
        return "Qt Multimedia is not installed (Arch: qt6-multimedia)"
    if QMediaDevices.defaultAudioOutput().isNull():
        return "no audio output device found"
    return ""


class EngineSoundPlayer(QObject):
    def __init__(self, source: Callable[[], dict | None], parent: QObject | None = None):
        """``source()`` returns the latest snapshot, or None for silence (e.g. simulation paused)."""
        super().__init__(parent)
        self.source = source
        self.volume = 0.7
        self.profile = "stock"
        self.error = ""
        self._sink = None
        self._io = None
        self._synth: EngineSound | None = None
        self._timer = QTimer(self)
        self._timer.setInterval(10)
        self._timer.timeout.connect(self._feed)

    @property
    def playing(self) -> bool:
        return self._sink is not None

    def start(self) -> bool:
        if self._sink is not None:
            return True
        self.error = unavailable()
        if self.error:
            return False
        from PySide6.QtMultimedia import QAudioFormat, QAudioSink, QMediaDevices

        fmt = QAudioFormat()
        fmt.setSampleRate(SR)
        fmt.setChannelCount(1)
        fmt.setSampleFormat(QAudioFormat.SampleFormat.Int16)
        device = QMediaDevices.defaultAudioOutput()
        if not device.isFormatSupported(fmt):
            self.error = f"{device.description()} does not support 44.1 kHz 16-bit audio"
            return False
        sink = QAudioSink(device, fmt, self)
        sink.setBufferSize(int(SR * 2 * TARGET_S * 2))
        io = sink.start()
        if io is None or sink.error().name != "NoError":  # QAudio / QtAudio enum, depending on the Qt version
            self.error = f"could not open {device.description()}"
            sink.stop()
            return False
        self._sink, self._io = sink, io
        self._synth = EngineSound(SR, profile=self.profile)
        self._timer.start()
        self._feed()
        return True

    def set_profile(self, profile: str) -> None:
        """Sound type (see synth.PROFILES); takes effect at once while playing."""
        self.profile = profile if profile in PROFILES else "stock"
        if self._synth is not None:
            self._synth = EngineSound(SR, profile=self.profile)

    def stop(self) -> None:
        self._timer.stop()
        if self._sink is not None:
            self._sink.stop()
            self._sink.deleteLater()
        self._sink = self._io = None
        self._synth = None

    def _feed(self) -> None:
        sink, synth = self._sink, self._synth
        if sink is None or synth is None:
            return
        queued = sink.bufferSize() - sink.bytesFree()
        want = int(SR * 2 * TARGET_S) - queued
        if want < BLOCK * 2:
            return
        state = self.source()
        blocks = []
        for _ in range(want // (BLOCK * 2)):
            if state is None:
                blocks.append(b"\x00\x00" * BLOCK)
                synth._rpm = 0.0
            else:
                pcm = EngineSound.master(synth.render(BLOCK, state), self.volume)
                blocks.append((pcm * 32767).astype("<i2").tobytes())
        self._io.write(b"".join(blocks))
