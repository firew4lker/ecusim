# SPDX-License-Identifier: GPL-3.0-or-later
"""ELM327 tab: switch each emulated adapter transport on or off (DESIGN §7.7.2)."""

from __future__ import annotations

import time

from PySide6.QtCore import Qt
from PySide6.QtWidgets import (
    QApplication,
    QCheckBox,
    QComboBox,
    QDialog,
    QDialogButtonBox,
    QDoubleSpinBox,
    QFormLayout,
    QFrame,
    QGroupBox,
    QHBoxLayout,
    QLabel,
    QLineEdit,
    QPlainTextEdit,
    QPushButton,
    QScrollArea,
    QSpinBox,
    QSplitter,
    QVBoxLayout,
    QWidget,
)

from ..elm import devlink
from ..elm.emulator import IDENTITIES
from ..elm.manager import KINDS, unavailable
from ..elm.transports import default_pty_link
from .controller import SimController

TITLES = {
    "tcp": "Wi-Fi / TCP",
    "pty": "Virtual serial port",
    "serial": "Existing serial port",
    "bt": "Bluetooth",
}
HELP = {
    "tcp": "For apps with a Wi-Fi adapter option (Torque, Car Scanner, OBD Auto Doctor) and python-OBD.",
    "pty": "A serial port that exists only while this is on. Linux programs look for ports in /dev: "
           "do the one-time setup once, then choose the /dev name in the program.",
    "serial": "Windows: one end of a com0com pair (the app opens the other end). "
              "Or a real USB-serial null-modem cable to another computer.",
    "bt": "Android apps that pair with 'OBDII' Bluetooth adapters. Pair the phone with this computer first.",
}


class ElmPanel(QWidget):
    def __init__(self, ctl: SimController, parent: QWidget | None = None):
        super().__init__(parent)
        self.ctl = ctl
        self.mgr = ctl.elm
        s = self.mgr.settings
        self.switch: dict[str, QCheckBox] = {}
        self.state: dict[str, QLabel] = {}
        self.fields: dict[str, list[QWidget]] = {}
        self._log_seen = None
        self._addr_cache = None

        # ---- shared options
        self.identity = QComboBox()
        self.identity.setEditable(True)
        self.identity.addItems(list(IDENTITIES))
        self.identity.setCurrentText(s["identity"])
        self.identity.currentTextChanged.connect(lambda t: self._option(identity=t.strip() or IDENTITIES[0]))
        self.latency = QDoubleSpinBox()
        self.latency.setRange(0.0, 500.0)
        self.latency.setSuffix(" ms")
        self.latency.setValue(float(s["latency_ms"]))
        self.latency.setToolTip("How long the adapter takes to answer a request. A real ELM327 takes 30–60 ms.")
        self.latency.valueChanged.connect(lambda v: self._option(latency_ms=v))
        opt = QFormLayout()
        opt.addRow("Reports itself as", self.identity)
        opt.addRow("Response time", self.latency)
        note = QLabel("Every connection is a separate adapter: switch on only the ones you need. "
                      "Each one serves one app at a time. The car's protocol follows the CAN tab settings "
                      "(11/29-bit, 500/250 kbit/s); the CAN adapter itself is not needed.")
        note.setWordWrap(True)
        opt.addRow(note)
        options = QGroupBox("Adapter")
        options.setLayout(opt)

        # ---- transports
        self.tcp_port = QSpinBox()
        self.tcp_port.setRange(1, 65535)
        self.tcp_port.setValue(int(s["tcp"]["port"]))
        self.tcp_net = QCheckBox("Allow phones and other computers to connect")
        self.tcp_net.setChecked(bool(s["tcp"]["network"]))
        self.tcp_net.setToolTip("Off: only programs on this computer can connect (127.0.0.1).")
        self.dev_name = QLineEdit(s["pty"]["dev_name"])
        self.dev_name.setPlaceholderText(devlink.DEFAULT_NAME)
        self.dev_name.setToolTip("The name programs see in /dev. Some programs only list names such as "
                                 "ttyUSB… or ttyS…; pick one that does not exist yet, e.g. ttyUSB-ELM327.")
        self.dev_setup = QPushButton("One-time setup…")
        self.dev_setup.clicked.connect(self._dev_setup)
        self.dev_state = QLabel("")
        self.dev_state.setWordWrap(True)
        self.ser_port = QComboBox()
        self.ser_port.setEditable(True)
        self.ser_refresh = QPushButton("Rescan")
        self.ser_refresh.clicked.connect(self._scan_ports)
        self.ser_port.setCurrentText(s["serial"]["port"])
        self._ports_scanned = False  # listed when the tab is first shown: it calls into the OS (SetupAPI on Windows)
        self.ser_baud = QComboBox()
        self.ser_baud.setEditable(True)
        self.ser_baud.addItems(["9600", "38400", "57600", "115200", "230400", "500000"])
        self.ser_baud.setCurrentText(str(s["serial"]["baud"]))
        self.bt_name = QLineEdit(s["bt"]["name"])
        self.bt_rename = QCheckBox("Rename this computer's Bluetooth to it while on")
        self.bt_rename.setChecked(bool(s["bt"]["rename"]))
        self.bt_rename.setToolTip("Many apps list only devices called OBDII / OBD2 / ELM327. "
                                  "The old name comes back when this is switched off.")

        ser_row = QHBoxLayout()
        ser_row.addWidget(self.ser_port, 1)
        ser_row.addWidget(self.ser_refresh)
        rows = {
            "tcp": [("Port", self.tcp_port), ("", self.tcp_net)],
            "pty": ([] if devlink.supported() else
                    [("Name in /dev", self._row(self.dev_name, self.dev_setup)), ("", self.dev_state)]),
            "serial": [("Port", ser_row), ("Baud rate", self.ser_baud)],
            "bt": [("Name", self.bt_name), ("", self.bt_rename)],
        }
        self.fields = {"tcp": [self.tcp_port, self.tcp_net], "pty": [self.dev_name],
                       "serial": [self.ser_port, self.ser_refresh, self.ser_baud],
                       "bt": [self.bt_name, self.bt_rename]}

        col = QVBoxLayout()
        col.addWidget(options)
        for kind in KINDS:
            box = QGroupBox(TITLES[kind])
            form = QFormLayout(box)
            sw = QCheckBox("On")
            sw.toggled.connect(lambda on, k=kind: self._toggle(k, on))
            st = QLabel("off")
            st.setWordWrap(True)
            st.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)  # copy the address
            head = QHBoxLayout()
            head.addWidget(sw)
            head.addWidget(st, 1)
            form.addRow(head)
            helptext = QLabel(HELP[kind])
            helptext.setWordWrap(True)
            helptext.setStyleSheet("color: palette(placeholder-text);")
            form.addRow(helptext)
            for label, w in rows[kind]:
                form.addRow(label, w)
            reason = unavailable(kind)
            if reason:
                sw.setEnabled(False)
                for w in self.fields[kind]:
                    w.setEnabled(False)
                st.setText(reason)
            self.switch[kind], self.state[kind] = sw, st
            col.addWidget(box)
        col.addStretch(1)
        left = QWidget()
        left.setLayout(col)
        scroll = QScrollArea()
        scroll.setWidget(left)
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QFrame.Shape.NoFrame)

        # ---- conversation
        self.log = QPlainTextEdit()
        self.log.setReadOnly(True)
        self.log.setMaximumBlockCount(400)
        self.log.setFont(_mono())
        self.log_pause = QCheckBox("Pause")
        lbox = QGroupBox("What the app sends (→) and the adapter answers (←)")
        ll = QVBoxLayout(lbox)
        ll.addWidget(self.log_pause)
        ll.addWidget(self.log, 1)

        split = QSplitter()
        split.addWidget(scroll)
        split.addWidget(lbox)
        split.setStretchFactor(0, 2)
        split.setStretchFactor(1, 3)
        lay = QVBoxLayout(self)
        lay.addWidget(split)
        self.sync()

    @staticmethod
    def _row(*widgets) -> QHBoxLayout:
        row = QHBoxLayout()
        for i, w in enumerate(widgets):
            row.addWidget(w, 1 if i == 0 else 0)
        return row

    # ------------------------------------------------------------------ /dev name
    def _dev_name(self) -> str:
        return self.dev_name.text().strip() or devlink.DEFAULT_NAME

    def _pty_target(self):
        t = self.mgr.transports.get("pty")
        if t is not None and t.running:
            return t.link
        link = self.mgr.settings["pty"]["link"]  # ecusim's own link: only changeable with --elm-pty PATH
        from pathlib import Path

        return Path(link) if link else default_pty_link()

    def _dev_setup(self) -> None:
        name = self._dev_name()
        target = self._pty_target()
        if devlink.valid_name(name):
            self.mgr.update("pty", dev_name=name)
            self._save()
        if not devlink.valid_name(name):
            text, cmds = f"“{name}” is not a usable device name: use letters, digits, '.', '_' or '-'.", ""
        elif devlink.state(name, target) == "taken":
            text, cmds = (f"/dev/{name} already exists and is not ecusim's link (a real device?). "
                          "Choose another name."), ""
        else:
            install, remove = devlink.setup_commands(name, target)
            when = ("It survives reboots: you only do this once." if devlink.survives_reboot()
                    else "Without systemd the link disappears at the next reboot; run it again then.")
            text = (f"Linux programs look for serial ports in /dev, which only the administrator can change. "
                    f"Run these commands once in a terminal (they ask for your password) to create "
                    f"<b>/dev/{name}</b>. {when}<br><br>"
                    f"ecusim does not run them itself. Afterwards choose /dev/{name} in the diagnostic "
                    f"program while the virtual serial port is on.")
            cmds = install
            text += f"<br><br>To undo it later:<br><code>{remove}</code>"
        dlg = QDialog(self)
        dlg.setWindowTitle(f"Permanent name /dev/{name}")
        lay = QVBoxLayout(dlg)
        lbl = QLabel(text)
        lbl.setWordWrap(True)
        lbl.setTextInteractionFlags(lbl.textInteractionFlags() | Qt.TextInteractionFlag.TextSelectableByMouse)
        lay.addWidget(lbl)
        buttons = QDialogButtonBox(QDialogButtonBox.StandardButton.Close)
        if cmds:
            box = QPlainTextEdit(cmds)
            box.setReadOnly(True)
            box.setFont(_mono())
            box.setMinimumWidth(640)
            box.setFixedHeight(box.fontMetrics().lineSpacing() * (cmds.count("\n") + 3))
            lay.addWidget(box)
            copy = buttons.addButton("Copy commands", QDialogButtonBox.ButtonRole.ActionRole)
            copy.clicked.connect(lambda: QApplication.clipboard().setText(cmds))
        buttons.rejected.connect(dlg.reject)
        lay.addWidget(buttons)
        self._dialog = dlg  # tests look at it
        dlg.open()

    def _refresh_dev_state(self) -> None:
        if devlink.supported():
            return
        name = self._dev_name()
        st = devlink.state(name, self._pty_target()) if devlink.valid_name(name) else "invalid"
        msg = {
            "ok": f"<b style='color:#3a3'>/dev/{name} is set up</b>: choose it in the program.",
            "missing": f"/dev/{name} is not set up yet: click <i>One-time setup…</i>",
            "other": f"/dev/{name} points somewhere else (another link path?): run the setup again.",
            "taken": f"<span style='color:#d33'>/dev/{name} is another device: choose another name.</span>",
            "invalid": "<span style='color:#d33'>not a usable device name</span>",
        }[st]
        if self.dev_state.text() != msg:
            self.dev_state.setText(msg)

    # ------------------------------------------------------------------ actions
    def showEvent(self, ev) -> None:  # noqa: N802
        if not self._ports_scanned:
            self._ports_scanned = True
            self._scan_ports()
        super().showEvent(ev)

    def _scan_ports(self) -> None:
        current = self.ser_port.currentText()
        self.ser_port.clear()
        try:
            from serial.tools import list_ports

            self.ser_port.addItems(sorted(p.device for p in list_ports.comports()))
        except Exception:
            pass
        self.ser_port.setCurrentText(current)

    def _option(self, **values) -> None:
        self.mgr.update(None, **values)
        self._save()

    def _settings_from_widgets(self, kind: str) -> dict:
        if kind == "tcp":
            return {"port": self.tcp_port.value(), "network": self.tcp_net.isChecked()}
        if kind == "pty":
            return {"dev_name": self._dev_name()}
        if kind == "serial":
            baud = self.ser_baud.currentText().strip()
            return {"port": self.ser_port.currentText().strip(), "baud": int(baud) if baud.isdigit() else 38400}
        return {"name": self.bt_name.text().strip() or "OBDII", "rename": self.bt_rename.isChecked()}

    def _toggle(self, kind: str, on: bool) -> None:
        self._addr_cache = None
        if on:
            self.mgr.update(kind, **self._settings_from_widgets(kind))
        try:
            self.mgr.set_enabled(kind, on)
        except Exception:
            self.mgr.settings[kind]["enabled"] = False  # the error stays visible in the status line
        self._save()
        self.sync()

    def _save(self) -> None:
        try:
            self.mgr.save()
        except OSError:
            pass

    # ------------------------------------------------------------------ display
    def sync(self) -> None:
        for kind in KINDS:
            reason = unavailable(kind)
            if reason:
                continue
            running = self.mgr.is_running(kind)
            sw = self.switch[kind]
            sw.blockSignals(True)
            sw.setChecked(running)
            sw.blockSignals(False)
            for w in self.fields[kind]:
                w.setEnabled(not running)
        self.refresh_status()

    def refresh_status(self) -> None:
        self._refresh_dev_state()
        for kind in KINDS:
            if unavailable(kind):
                continue
            text = self.mgr.status(kind)
            t = self.mgr.transports.get(kind)
            failed = t is not None and bool(t.error)
            if self.mgr.is_running(kind):
                c = self.mgr.counters(kind)
                text += f" · {c['requests']} requests, {c['responses']} answered"
                if kind == "tcp":
                    text += "<br>" + self._tcp_address_text(t)
                note = self.mgr.note(kind)
                if note:
                    text += f"<br><i>{note}</i>"
            if failed:
                text = f"<span style='color:#d33'>{text}</span>"
            elif self.mgr.is_running(kind):
                text = f"<b style='color:#3a3'>On</b> — {text}"
            self.state[kind].setText(text)
            if failed and self.switch[kind].isChecked():
                self.switch[kind].blockSignals(True)
                self.switch[kind].setChecked(False)
                self.switch[kind].blockSignals(False)
                for w in self.fields[kind]:
                    w.setEnabled(True)

    def _tcp_address_text(self, t) -> str:
        """Where to point the app, refreshed every few seconds (networks come and go)."""
        now = time.monotonic()
        if self._addr_cache is None or now - self._addr_cache[0] > 5.0:
            self._addr_cache = (now, t.connect_addresses())
        port = t.port
        addrs = self._addr_cache[1]
        if addrs[0][0] == "127.0.0.1":
            return (f"Connect the app to <b>127.0.0.1</b> port <b>{port}</b> (programs on this computer; tick "
                    f"<i>Allow phones…</i> for other devices)")
        lines = [f"<b>{ip}</b>" + (f" ({kind})" if kind else "") for ip, kind in addrs]
        head = "In the app choose a Wi-Fi adapter: IP " + lines[0] + f", port <b>{port}</b>"
        if len(lines) > 1:
            head += "<br>Other networks of this computer: " + ", ".join(lines[1:])
        return head + "<br><small>The phone must be on the same network.</small>"

    def refresh(self) -> None:
        self.refresh_status()
        if self.log_pause.isChecked():
            return
        lines = list(self.mgr.log)
        key = (len(lines), lines[-1].t if lines else 0.0)
        if key == self._log_seen:
            return
        self._log_seen = key
        arrows = {"app": "→", "elm": "←", "info": "·"}
        self.log.setPlainText("\n".join(f"[{TITLES[ln.kind]}] {arrows.get(ln.who, ' ')} {ln.text}"
                                        for ln in lines[-300:]))
        self.log.verticalScrollBar().setValue(self.log.verticalScrollBar().maximum())


def _mono():
    from PySide6.QtGui import QFont

    f = QFont("monospace")
    f.setStyleHint(QFont.StyleHint.Monospace)
    return f
