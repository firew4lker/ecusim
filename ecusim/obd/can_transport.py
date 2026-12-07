# SPDX-License-Identifier: GPL-3.0-or-later
"""CAN side of the ECU: python-can bus, ISO 15765-4 addressing, ISO-TP, response scheduling (DESIGN §7.1).

Supported python-can interfaces include socketcan (Linux, incl. vcan), slcan, pcan, kvaser,
gs_usb, virtual (in-process) and udp_multicast (cross-process testing without hardware).
"""

from __future__ import annotations

import threading
import time
from collections import deque
from dataclasses import dataclass
from typing import Callable

import can

from .isotp import IsoTpConfig, IsoTpLink

ADDR_11BIT = {"functional": 0x7DF, "request": 0x7E0, "response": 0x7E8}
ADDR_29BIT = {"functional": 0x18DB33F1, "request": 0x18DA10F1, "response": 0x18DAF110}

# Interfaces where python-can sets the bitrate itself. For socketcan the bitrate is set with `ip link`.
_BITRATE_INTERFACES = {"pcan", "kvaser", "slcan", "gs_usb", "vector", "ixxat", "cantact", "usb2can", "serial",
                       "robotell", "seeedstudio", "canalystii", "systec", "neovi", "nican", "nixnet", "etas", "iscan"}


@dataclass
class CanConfig:
    interface: str = "virtual"
    channel: str = "ecusim"
    bitrate: int = 500_000
    extended: bool = False  # 29-bit identifiers
    padding: int | None = 0xAA
    response_delay_ms: float = 0.0
    tty_baudrate: int | None = None  # serial-line adapters (slcan on ttyUSB/COM); ignored by USB-CDC ttyACM

    @property
    def addr(self) -> dict[str, int]:
        return ADDR_29BIT if self.extended else ADDR_11BIT


def open_bus(cfg: CanConfig, **extra) -> can.BusABC:
    kwargs: dict = {"interface": cfg.interface, "channel": cfg.channel}
    if cfg.interface in _BITRATE_INTERFACES:
        kwargs["bitrate"] = cfg.bitrate
    if cfg.tty_baudrate:
        if cfg.interface == "slcan":
            kwargs["tty_baudrate"] = cfg.tty_baudrate
        elif cfg.interface in ("serial", "robotell", "seeedstudio"):
            kwargs["baudrate"] = cfg.tty_baudrate
    kwargs.update(extra)
    return can.Bus(**kwargs)


@dataclass
class TraceEntry:
    t: float
    direction: str  # "rx" | "tx"
    arb_id: int
    extended: bool
    data: bytes


# Physical addressing of each module (ISO 15765-4): request / response identifiers
MODULE_ADDR = {
    "ECM": ({"request": 0x7E0, "response": 0x7E8}, {"request": 0x18DA10F1, "response": 0x18DAF110}),
    "TCM": ({"request": 0x7E1, "response": 0x7E9}, {"request": 0x18DA18F1, "response": 0x18DAF118}),
    # the hybrid's modules (DESIGN §18.5)
    "HCM": ({"request": 0x7E2, "response": 0x7EA}, {"request": 0x18DA1AF1, "response": 0x18DAF11A}),
    "BMS": ({"request": 0x7E3, "response": 0x7EB}, {"request": 0x18DA1BF1, "response": 0x18DAF11B}),
}
MODULE_DELAY_S = 0.004  # each further module answers a functional request a little later


def module_addr(name: str, extended: bool) -> dict[str, int]:
    a11, a29 = MODULE_ADDR[name]
    return dict(a29 if extended else a11, functional=(ADDR_29BIT if extended else ADDR_11BIT)["functional"])


class _Node:
    def __init__(self, name: str, handler: Callable[[bytes, bool], bytes | None], cfg: CanConfig):
        self.name = name
        self.handler = handler
        a = module_addr(name, cfg.extended)
        self.request_id, self.response_id = a["request"], a["response"]
        self.link = IsoTpLink(IsoTpConfig(padding=cfg.padding))


class EcuCanServer:
    """Runs the car's diagnostic CAN endpoints on one thread: the ECM, and any further modules (the TCM of the
    automatic gearbox). A module whose handler returns None stays silent, as if it were not fitted."""

    def __init__(
        self,
        cfg: CanConfig,
        handler: Callable[[bytes, bool], bytes | None],
        powered: Callable[[], bool],
        bus: can.BusABC | None = None,
        trace_len: int = 2000,
        modules: list[tuple[str, Callable[[bytes, bool], bytes | None]]] = (),
    ):
        self.cfg = cfg
        self.handler = handler
        self.powered = powered
        self._bus = bus
        self._own_bus = bus is None
        self.nodes = [_Node("ECM", handler, cfg)] + [_Node(n, h, cfg) for n, h in modules]
        self.link = self.nodes[0].link  # the ECM's (kept for callers and tests)
        self.trace: deque[TraceEntry] = deque(maxlen=trace_len)
        self.stats = {"rx": 0, "tx": 0, "requests": 0, "responses": 0, "errors": 0}
        self._pending: list[tuple[float, _Node, bytes]] = []
        self._thread: threading.Thread | None = None
        self._stop = threading.Event()

    # ------------------------------------------------------------------ lifecycle
    def start(self) -> None:
        if self._bus is None:
            self._bus = open_bus(self.cfg)
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name="ecu-can", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread:
            self._thread.join(timeout=2.0)
        if self._own_bus and self._bus is not None:
            self._bus.shutdown()
            self._bus = None

    # ------------------------------------------------------------------ internals
    def _send(self, node: _Node, payload: bytes, now: float) -> None:
        msg = can.Message(arbitration_id=node.response_id, is_extended_id=self.cfg.extended, data=payload)
        try:
            self._bus.send(msg)
        except can.CanError:
            self.stats["errors"] += 1
            return
        self.stats["tx"] += 1
        self.trace.append(TraceEntry(now, "tx", node.response_id, self.cfg.extended, bytes(payload)))

    def _dispatch(self, node: _Node, index: int, request: bytes, functional: bool, now: float) -> None:
        self.stats["requests"] += 1
        resp = node.handler(request, functional)
        if resp is None:
            return
        self.stats["responses"] += 1
        due = now + self.cfg.response_delay_ms / 1000.0 + index * MODULE_DELAY_S
        self._pending.append((due, node, resp))

    def _on_message(self, msg: can.Message, now: float) -> None:
        if msg.is_extended_id != self.cfg.extended or msg.is_error_frame or msg.is_remote_frame:
            return
        functional_id = (ADDR_29BIT if self.cfg.extended else ADDR_11BIT)["functional"]
        if msg.arbitration_id != functional_id and all(msg.arbitration_id != n.request_id for n in self.nodes):
            return
        self.stats["rx"] += 1
        self.trace.append(TraceEntry(now, "rx", msg.arbitration_id, msg.is_extended_id, bytes(msg.data)))
        if not self.powered():
            return  # key off: the modules are not on the bus
        data = bytes(msg.data)
        if msg.arbitration_id == functional_id:
            # Functional requests must be single frames; every module answers for itself
            if data and (data[0] >> 4) == 0 and 1 <= (data[0] & 0x0F) <= min(7, len(data) - 1):
                for i, node in enumerate(self.nodes):
                    self._dispatch(node, i, data[1 : 1 + (data[0] & 0x0F)], True, now)
            return
        for i, node in enumerate(self.nodes):
            if msg.arbitration_id == node.request_id:
                node.link.on_frame(data, now)
                while node.link.rx_queue:
                    self._dispatch(node, i, node.link.rx_queue.popleft(), False, now)

    def _run(self) -> None:
        bus = self._bus
        while not self._stop.is_set():
            now = time.monotonic()
            wait = 0.005
            for node in self.nodes:
                nd = node.link.next_deadline()
                if nd is not None:
                    wait = max(0.0, min(wait, nd - now))
            if self._pending:
                wait = max(0.0, min(wait, min(d for d, _, _ in self._pending) - now))
            try:
                msg = bus.recv(timeout=wait)
            except can.CanError:
                self.stats["errors"] += 1
                msg = None
            now = time.monotonic()
            if msg is not None:
                self._on_message(msg, now)
            if self._pending:
                ready = [p for p in self._pending if p[0] <= now]
                self._pending = [p for p in self._pending if p[0] > now]
                for _, node, resp in ready:
                    node.link.send(resp, now)
            for node in self.nodes:
                for payload in node.link.poll(now):
                    self._send(node, payload, now)
                if node.link.errors:
                    self.stats["errors"] += len(node.link.errors)
                    node.link.errors.clear()
