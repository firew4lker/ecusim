# SPDX-License-Identifier: GPL-3.0-or-later
"""Driver controls: key switch, pedals, H-pattern shifter, switches (DESIGN §9.2)."""

from __future__ import annotations

from PySide6.QtCore import QPointF, QRectF, Qt, Signal
from PySide6.QtGui import QColor, QFont, QPainter, QPen
from PySide6.QtWidgets import (
    QCheckBox,
    QComboBox,
    QGridLayout,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QSizePolicy,
    QSlider,
    QVBoxLayout,
    QWidget,
)

from ..sound.synth import PROFILE_NAMES

KEY_POSITIONS = ["off", "acc", "on", "start"]


class KeySwitch(QWidget):
    """OFF / ACC / ON plus a momentary START button (spring-returns to ON)."""

    key_changed = Signal(str)

    def __init__(self, parent: QWidget | None = None):
        super().__init__(parent)
        lay = QHBoxLayout(self)
        lay.setContentsMargins(0, 0, 0, 0)
        self.buttons: dict[str, QPushButton] = {}
        for k in KEY_POSITIONS:
            b = QPushButton(k.upper())
            b.setCheckable(k != "start")
            b.setMinimumHeight(34)
            b.setFocusPolicy(Qt.FocusPolicy.NoFocus)
            lay.addWidget(b)
            self.buttons[k] = b
        for k in ("off", "acc", "on"):
            self.buttons[k].clicked.connect(lambda _=False, k=k: self.key_changed.emit(k))
        st = self.buttons["start"]
        st.setToolTip("Hold to crank (keyboard: K)")
        st.pressed.connect(lambda: self.key_changed.emit("start"))
        st.released.connect(lambda: self.key_changed.emit("on"))
        self.show_key("off")

    def show_key(self, key: str) -> None:
        for k, b in self.buttons.items():
            if b.isCheckable():
                b.setChecked(k == key or (key == "start" and k == "on"))
        self.buttons["start"].setDown(key == "start")


class Pedal(QWidget):
    """Vertical pedal: drag with the mouse, springs back on release unless held."""

    value_changed = Signal(float)

    def __init__(self, name: str, color: QColor, parent: QWidget | None = None):
        super().__init__(parent)
        self.name = name
        self.color = color
        self.value = 0.0
        self.hold = False
        self._dragging = False
        self.setMinimumSize(56, 110)
        self.setSizePolicy(QSizePolicy.Policy.Preferred, QSizePolicy.Policy.Expanding)
        self.setToolTip(f"{name}: drag down to press. Right-click toggles hold.")

    def set_value(self, v: float, emit: bool = True) -> None:
        v = min(max(v, 0.0), 1.0)
        if abs(v - self.value) > 1e-4:
            self.value = v
            self.update()
            if emit:
                self.value_changed.emit(v)

    def _bar(self) -> QRectF:
        return QRectF(8, 22, self.width() - 16, self.height() - 44)

    def _from_y(self, y: float) -> float:
        b = self._bar()
        return (y - b.top()) / b.height()

    def mousePressEvent(self, ev) -> None:  # noqa: N802
        if ev.button() == Qt.MouseButton.RightButton:
            self.hold = not self.hold
            self.update()
            return
        self._dragging = True
        self.set_value(self._from_y(ev.position().y()))

    def mouseMoveEvent(self, ev) -> None:  # noqa: N802
        if self._dragging:
            self.set_value(self._from_y(ev.position().y()))

    def mouseReleaseEvent(self, ev) -> None:  # noqa: N802
        self._dragging = False
        if ev.button() == Qt.MouseButton.LeftButton and not self.hold:
            self.set_value(0.0)

    def paintEvent(self, _ev) -> None:  # noqa: N802
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        b = self._bar()
        p.setPen(QPen(QColor(90, 96, 108), 1.5))
        p.setBrush(QColor(30, 33, 40))
        p.drawRoundedRect(b, 6, 6)
        fill = QRectF(b.left(), b.top(), b.width(), b.height() * self.value)
        p.setPen(Qt.PenStyle.NoPen)
        p.setBrush(self.color)
        p.drawRoundedRect(fill, 6, 6)
        f = QFont(self.font())
        f.setPixelSize(11)
        f.setBold(True)
        p.setFont(f)
        p.setPen(self.palette().text().color())
        p.drawText(QRectF(0, 0, self.width(), 20), Qt.AlignmentFlag.AlignCenter, self.name)
        p.drawText(QRectF(0, self.height() - 20, self.width(), 20), Qt.AlignmentFlag.AlignCenter,
                   f"{self.value * 100:.0f}%" + (" ⏸" if self.hold else ""))
        p.end()


class Shifter(QWidget):
    """Clickable H-pattern: R 1 3 5 on top, 2 4 6 below, N in the middle."""

    gear_requested = Signal(int)

    LAYOUT = {-1: (0, 0), 1: (1, 0), 3: (2, 0), 5: (3, 0), 2: (1, 2), 4: (2, 2), 6: (3, 2), 0: (1.5, 1)}

    def __init__(self, parent: QWidget | None = None):
        super().__init__(parent)
        self.gear = 0
        self.refused = False
        self.setMinimumSize(200, 110)
        self.setToolTip("Click a gear (keyboard: 1-6, R, N). Needs the clutch pressed.")

    def _pos(self, gear: int) -> QPointF:
        col, row = self.LAYOUT[gear]
        w, h = self.width(), self.height()
        return QPointF(w * (0.14 + 0.24 * col), h * (0.17 + 0.33 * row))

    def mousePressEvent(self, ev) -> None:  # noqa: N802
        pos = ev.position()
        best = min(self.LAYOUT, key=lambda g: (self._pos(g) - pos).manhattanLength())
        if (self._pos(best) - pos).manhattanLength() < 60:
            self.gear_requested.emit(best)

    def paintEvent(self, _ev) -> None:  # noqa: N802
        p = QPainter(self)
        p.setRenderHint(QPainter.RenderHint.Antialiasing)
        p.setPen(QPen(QColor(110, 116, 128), 4, Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap))
        mid_y = self._pos(0).y()
        p.drawLine(QPointF(self._pos(-1).x(), mid_y), QPointF(self._pos(5).x(), mid_y))
        for g in (-1, 1, 3, 5):
            p.drawLine(self._pos(g), QPointF(self._pos(g).x(), mid_y))
        for g in (2, 4, 6):
            p.drawLine(self._pos(g), QPointF(self._pos(g).x(), mid_y))
        f = QFont(self.font())
        f.setPixelSize(14)
        f.setBold(True)
        p.setFont(f)
        for g in self.LAYOUT:
            c = self._pos(g)
            active = g == self.gear
            color = QColor(220, 60, 60) if (active and self.refused) else QColor(255, 140, 40) if active else QColor(
                52, 56, 66)
            r = 16 if g != 0 else 12
            p.setPen(QPen(QColor(150, 156, 168), 1.5))
            p.setBrush(color)
            p.drawEllipse(c, r, r)
            p.setPen(QColor(255, 255, 255))
            label = {-1: "R", 0: "N"}.get(g, str(g))
            p.drawText(QRectF(c.x() - r, c.y() - r, 2 * r, 2 * r), Qt.AlignmentFlag.AlignCenter, label)
        p.end()


class Selector(QWidget):
    """Automatic gearbox selector P R N D M with + / - for manual mode (tapping + or - in D also selects M)."""

    selector_requested = Signal(str)
    tip_requested = Signal(int)

    def __init__(self, parent: QWidget | None = None):
        super().__init__(parent)
        lay = QHBoxLayout(self)
        lay.setContentsMargins(0, 0, 0, 0)
        self.buttons: dict[str, QPushButton] = {}
        for pos in "PRNDMB":
            b = QPushButton(pos)
            b.setCheckable(True)
            b.setFixedSize(38, 38)
            b.setFocusPolicy(Qt.FocusPolicy.NoFocus)
            f = QFont(b.font())
            f.setBold(True)
            f.setPixelSize(16)
            b.setFont(f)
            b.clicked.connect(lambda _c, p=pos: self.selector_requested.emit(p))
            self.buttons[pos] = b
            lay.addWidget(b)
        lay.addSpacing(10)
        self.tips: list[QPushButton] = []
        for txt, step in (("−", -1), ("+", +1)):
            b = QPushButton(txt)
            b.setFixedSize(34, 38)
            b.setFocusPolicy(Qt.FocusPolicy.NoFocus)
            b.setToolTip("Manual mode: one gear down / up (from D it switches to M)")
            b.clicked.connect(lambda _c, s=step: self.tip_requested.emit(s))
            lay.addWidget(b)
            self.tips.append(b)
        self.buttons["B"].setVisible(False)
        self.buttons["B"].setToolTip("B: more regenerative braking when you lift off (long descents)")
        lay.addStretch(1)
        self.gear_lbl = QLabel("P")
        f = QFont(self.font())
        f.setBold(True)
        f.setPixelSize(20)
        self.gear_lbl.setFont(f)
        self.gear_lbl.setMinimumWidth(44)
        self.gear_lbl.setAlignment(Qt.AlignmentFlag.AlignCenter)
        lay.addWidget(self.gear_lbl)
        self.setToolTip("Keys: P R N D, + / - (manual mode), 1-6 in M. Leaving P needs the brake.")

    def set_hybrid(self, hybrid: bool) -> None:
        """The hybrid's selector: P R N D B, no manual mode."""
        self.buttons["M"].setVisible(not hybrid)
        self.buttons["B"].setVisible(hybrid)
        for b in self.tips:
            b.setVisible(not hybrid)
        self.setToolTip("Keys: P R N D B. Leaving P needs the brake." if hybrid else
                        "Keys: P R N D, + / - (manual mode), 1-6 in M. Leaving P needs the brake.")

    def show_state(self, selector: str, label: str, refused: bool) -> None:
        for pos, b in self.buttons.items():
            b.setChecked(pos == selector)
        self.gear_lbl.setText(label)
        self.gear_lbl.setStyleSheet("color: #d33;" if refused else "")


class DriverPanel(QWidget):
    HELP_MANUAL = ("<small><b>Keys:</b> W/↑ gas · S/↓ brake · Space clutch · 1-6 R N gears · "
                   "K hold to crank · H handbrake · L lights · [ ] hand throttle ∓5% · G release it · "
                   "M sound</small>")
    HELP_AUTO = ("<small><b>Keys:</b> W/↑ gas · S/↓ brake · P R N D selector (brake to leave P) · + / − manual "
                 "mode, 1-6 gear in M · K hold to crank (P or N) · H handbrake · L lights · [ ] hand throttle ∓5% · "
                 "G release it · M sound</small>")

    HELP_HYBRID = ("<small><b>Keys:</b> W/↑ gas · S/↓ brake · K with the brake pressed: READY (the engine starts "
                   "and stops by itself) · P R N D B selector (brake to leave P) · E EV mode · H handbrake · "
                   "L lights · M sound</small>")

    def set_gearbox(self, gearbox: str) -> None:
        """Manual: clutch and H-pattern shifter. Automatic: the selector instead. Hybrid: P R N D B and EV mode."""
        auto = gearbox in ("automatic", "ecvt")
        hybrid = gearbox == "ecvt"
        self.clutch.setVisible(not auto)
        self.gear_box.setVisible(not auto)
        self.sel_box.setVisible(auto)
        self.selector.set_hybrid(hybrid)
        self.ev.setVisible(hybrid)
        self.help_lbl.setText(self.HELP_HYBRID if hybrid else self.HELP_AUTO if auto else self.HELP_MANUAL)

    def __init__(self, parent: QWidget | None = None):
        super().__init__(parent)
        self.key = KeySwitch()
        self.clutch = Pedal("CLUTCH", QColor(80, 140, 255))
        self.brake = Pedal("BRAKE", QColor(230, 70, 60))
        self.gas = Pedal("GAS", QColor(70, 200, 100))
        self.shifter = Shifter()
        self.handbrake = QCheckBox("Handbrake (H)")
        self.ev = QCheckBox("EV mode (E)")
        self.ev.setToolTip("Hybrid: stay electric while the battery and the speed allow it")
        self.ev.setVisible(False)
        self.ac = QCheckBox("A/C")
        self.lights = QCheckBox("Lights (L)")
        self.sound = QCheckBox("Engine sound (M)")
        self.sound.setToolTip("Hear the engine: misfires, knock, leaks and the starter can be heard")
        self.volume = QSlider(Qt.Orientation.Horizontal)
        self.volume.setRange(0, 100)
        self.volume.setValue(70)
        self.volume.setToolTip("Engine sound volume")
        self.sound_type = QComboBox()
        for key, label in PROFILE_NAMES.items():
            self.sound_type.addItem(label, key)
        self.sound_type.setToolTip("Stock: the exhaust through a silencer. Sport: a straight pipe.")
        for w in (self.handbrake, self.ac, self.lights, self.sound, self.volume, self.sound_type, self.ev):
            w.setFocusPolicy(Qt.FocusPolicy.NoFocus)

        key_box = QGroupBox("Ignition")
        kl = QVBoxLayout(key_box)
        kl.addWidget(self.key)

        # Hand throttle: holds the gas at a set level; the pedal can still add more on top
        self.hand = QSlider(Qt.Orientation.Horizontal)
        self.hand.setRange(0, 100)
        self.hand.setPageStep(5)
        self.hand.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.hand.setToolTip("Hand throttle: keeps the gas at this level ( [ / ] adjust, G releases)")
        self.hand_lbl = QLabel("0 %")
        self.hand_lbl.setMinimumWidth(40)
        self.hand_zero = QPushButton("0")
        self.hand_zero.setFixedWidth(30)
        self.hand_zero.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        self.hand_zero.setToolTip("Release the hand throttle (G)")
        self.hand_zero.clicked.connect(lambda: self.hand.setValue(0))
        self.hand.valueChanged.connect(lambda v: self.hand_lbl.setText(f"{v} %"))

        pedal_box = QGroupBox("Pedals")
        pv = QVBoxLayout(pedal_box)
        pl = QHBoxLayout()
        for w in (self.clutch, self.brake, self.gas):
            pl.addWidget(w)
        pv.addLayout(pl, 1)
        hl = QHBoxLayout()
        hl.addWidget(QLabel("Hand throttle"))
        hl.addWidget(self.hand, 1)
        hl.addWidget(self.hand_lbl)
        hl.addWidget(self.hand_zero)
        pv.addSpacing(6)  # keep the pedal percentages clear of the hand-throttle row
        pv.addLayout(hl)

        gear_box = QGroupBox("Gearbox")
        gl = QVBoxLayout(gear_box)
        gl.addWidget(self.shifter)
        self.gear_box = gear_box
        self.selector = Selector()
        sel_box = QGroupBox("Automatic gearbox")
        QVBoxLayout(sel_box).addWidget(self.selector)
        self.sel_box = sel_box
        sel_box.setVisible(False)

        sw_box = QGroupBox("Switches")
        sl = QGridLayout(sw_box)
        sl.addWidget(self.handbrake, 0, 0)
        sl.addWidget(self.ac, 0, 1)
        sl.addWidget(self.lights, 1, 0)
        sl.addWidget(self.ev, 1, 1)
        sl.addWidget(self.sound, 2, 0)
        sl.addWidget(self.volume, 2, 1)
        sl.addWidget(self.sound_type, 3, 0, 1, 2)

        help_lbl = QLabel(self.HELP_MANUAL)
        help_lbl.setWordWrap(True)
        self.help_lbl = help_lbl

        lay = QVBoxLayout(self)
        lay.addWidget(key_box)
        lay.addWidget(pedal_box, 1)
        lay.addWidget(gear_box)
        lay.addWidget(sel_box)
        lay.addWidget(sw_box)
        lay.addWidget(help_lbl)
