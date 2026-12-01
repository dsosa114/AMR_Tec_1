"""
PASSIVE monitor of the vehicle CAN bus (and a fallback parser for the Interpreter's
USB debug line). Used by the shadow test with the remote control: it shows what the
RC driver is commanding, without ever transmitting.

CAN bus (from the AMR firmware, 250 kbit/s, standard 11-bit IDs, 1 data byte each):

    ID     sender       meaning                                   range
    0x100  Interpreter  steering command  (0 % = full left, 100 % = full right)  0-100
    0x101  Steering     steering position feedback (pot)          0-100
    0x200  Interpreter  brake command                              0-100
    0x201  Brake        brake position feedback                    0-100
    0x210  Interpreter  drive emergency (powertrain + brake)       0/1
    0x211  Interpreter  steering emergency (failsafe)              0/1
    0x300  Interpreter  throttle (PWM %)                           0-100
    0x301  Powertrain   throttle echo                              0-100
    0x310  Interpreter  enable relay                               0/1
    0x311  Powertrain   relay echo                                 0/1
    0x320  Interpreter  reverse                                    0/1
    0x321  Powertrain   reverse echo                               0/1
    0x330  Interpreter  high gear (informative)                    0/1

The Interpreter rebroadcasts the command IDs every 20 ms in every mode, so in RC mode
they ARE the driver's commands.

Listen-only: configure the interface so the Jetson can never put a frame or an ACK on
the bus (see examples/prueba_sombra_rc.py for the commands):
    sudo ip link set can0 down
    sudo ip link set can0 type can bitrate 250000 listen-only on
    sudo ip link set can0 up
"""
from __future__ import annotations

import re
import threading
import time
from dataclasses import dataclass, field

CAN_IDS = {
    0x100: "steer_pct", 0x101: "steer_fb_pct", 0x200: "brake_pct", 0x201: "brake_fb_pct",
    0x210: "emerg_drive", 0x211: "emerg_steer", 0x300: "throttle_pct", 0x301: "throttle_echo",
    0x310: "enable", 0x311: "relay_echo", 0x320: "reverse", 0x321: "reverse_echo",
    0x330: "high_gear",
}
COMMAND_FIELDS = ("steer_pct", "brake_pct", "throttle_pct", "enable", "reverse",
                  "emerg_drive", "emerg_steer", "high_gear")


@dataclass
class RcState:
    """Latest value and arrival time (monotonic, s) of every field."""
    values: dict = field(default_factory=dict)
    stamps: dict = field(default_factory=dict)
    counts: dict = field(default_factory=dict)
    source: str = ""

    def get(self, name: str, default=None):
        return self.values.get(name, default)

    def age(self, name: str, now: float | None = None) -> float:
        now = time.monotonic() if now is None else now
        t = self.stamps.get(name)
        return float("inf") if t is None else now - t

    def set(self, name: str, value, t: float) -> None:
        self.values[name] = value
        self.stamps[name] = t
        self.counts[name] = self.counts.get(name, 0) + 1

    def commands(self) -> dict:
        return {k: self.values.get(k) for k in COMMAND_FIELDS}


def decode_frame(arbitration_id: int, data: bytes):
    """(field name, value) for a known AMR frame, else None."""
    name = CAN_IDS.get(int(arbitration_id))
    if name is None or len(data) < 1:
        return None
    return name, int(data[0])


class CanBusMonitor:
    """
    Background reader. ``on_update(name, value, t)`` is called for every decoded frame
    (t = time.monotonic() - t0 when t0 is given). Never sends anything.
    """

    def __init__(self, interface: str = "socketcan", channel: str = "can0", bitrate: int = 250000,
                 on_update=None, t0: float | None = None, bus=None):
        self.interface, self.channel, self.bitrate = interface, channel, bitrate
        self.on_update = on_update
        self.t0 = t0
        self.state = RcState(source=f"CAN {interface}:{channel}")
        self._bus = bus
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self.error: str | None = None
        self.frames = 0
        self.unknown = 0

    def _open(self):
        if self._bus is not None:
            return self._bus
        import can  # python-can
        kw = {"interface": self.interface, "channel": self.channel}
        if self.interface != "socketcan":          # socketcan takes the bitrate from `ip link`
            kw["bitrate"] = self.bitrate
        # only receive the AMR frames
        kw["can_filters"] = [{"can_id": i, "can_mask": 0x7FF, "extended": False} for i in CAN_IDS]
        return can.Bus(**kw)

    def start(self) -> "CanBusMonitor":
        try:
            self._bus = self._open()
        except Exception as exc:                      # no adapter / interface down
            self.error = f"CAN not available ({self.interface}:{self.channel}): {exc}"
            return self
        self._thread = threading.Thread(target=self._loop, name="can-monitor", daemon=True)
        self._thread.start()
        return self

    def handle(self, arbitration_id: int, data: bytes, t: float | None = None) -> None:
        dec = decode_frame(arbitration_id, data)
        if t is None:
            t = time.monotonic() - (self.t0 or 0.0)
        if dec is None:
            self.unknown += 1
            return
        self.frames += 1
        self.state.set(dec[0], dec[1], t)
        if self.on_update:
            self.on_update(dec[0], dec[1], t)

    def _loop(self) -> None:
        while not self._stop.is_set():
            try:
                msg = self._bus.recv(timeout=0.2)
            except Exception as exc:
                self.error = f"CAN read error: {exc}"
                time.sleep(0.5)
                continue
            if msg is None or msg.is_error_frame or msg.is_remote_frame:
                continue
            self.handle(msg.arbitration_id, bytes(msg.data))

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
        if self._bus is not None:
            try:
                self._bus.shutdown()
            except Exception:
                pass


# ---------------------------------------------------------------- USB fallback
_DEBUG_RE = re.compile(
    r"DIR=(?P<dir>-?\d+)\s+FB=(?P<fb>-?\d+)\((?P<fbon>ON|--)\).*?VEL=(?P<vel>-?\d+)\s+BRK=(?P<brk>-?\d+)%"
    r"(?P<lock>\s*\[LOCK\])?.*?\|\s*(?P<gear>REV|F-HI|F-LO)\s*\|\s*EN=(?P<en>\d+)\s*\|\s*(?P<mode>RC|SERIAL|AUTO)")


def parse_interpreter_debug(line: str):
    """
    Parses the Interpreter v2.9 RC-mode debug line (printed every 500 ms on its USB port):
      CH1=.. CH7=.. | DIR=55 FB=54(ON) | VEL=80 BRK=0% | F-LO | EN=1 | RC | RX=123
    VEL is on the firmware's 0-200 scale: throttle % on CAN = VEL / 2.
    Returns a dict of RcState fields, or None.
    """
    m = _DEBUG_RE.search(line)
    if not m:
        return None
    gear = m.group("gear")
    out = {"steer_pct": int(m.group("dir")), "brake_pct": int(m.group("brk")),
           "throttle_pct": int(round(int(m.group("vel")) * 100 / 200)),
           "enable": int(m.group("en")), "reverse": int(gear == "REV"),
           "high_gear": int(gear == "F-HI"), "mode": m.group("mode"),
           "motor_locked": int(bool(m.group("lock")))}
    if m.group("fbon") == "ON":
        out["steer_fb_pct"] = int(m.group("fb"))
    return out
