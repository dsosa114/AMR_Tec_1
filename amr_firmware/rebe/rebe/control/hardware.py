"""
Hardware interfaces. This is the ONLY place that knows about serial ports,
the Interpreter's text protocol, CAN IDs or percent commands.

InterpreterSerial talks to the Interpreter node (Feather RP2040 CAN, firmware
v2.9) over USB serial in MODE SERIAL, one "ID value" line per field:
    100 <steer %>   200 <brake %>   300 <throttle %>   310 <enable>   320 <reverse>   330 <high gear>
    210 <emergency motriz>          211 <emergency steering>

FIRMWARE GAP (until the Interpreter gets a serial watchdog): the Interpreter
keeps re-broadcasting the last command if the PC stops talking. Work-around on
the PC side:
    * a sender thread transmits at ``send_rate`` and checks a deadline: if the
      master has not fed a command for ``deadline`` seconds it sends a safe stop
      (brake 100, throttle 0, enable 0, 210=1) and latches a fault;
    * atexit / SIGINT / SIGTERM / exceptions call emergency_stop().
This cannot protect against a PC freeze or a USB disconnect: the RC deadman
(CH3/CH5) must be held by an operator in every test.

FASE 1 (sin CAN): the Interpreter already streams one JSON telemetry object per
line (~20 Hz). ``_drain`` parses it, ``LinkMonitor`` checks heartbeat, command
echo (tx) and servo feedback (fb), and any failure latches a fault + safe stop
until ``clear_fault()`` (1.3, 1.4, 1.5, 1.7). The port is opened exclusive
(1.1) and ``read_feedback()`` returns the latest measurements.
"""
from __future__ import annotations

import atexit
import json
import signal
import threading
import time
from abc import ABC, abstractmethod

from ..config import HardwareParams
from .link_monitor import LinkMonitor, LinkParams, parse_line
from .mapping import ActuatorCommand, ActuatorMapper


class HardwareInterface(ABC):
    @abstractmethod
    def open(self) -> None: ...

    @abstractmethod
    def send(self, cmd: ActuatorCommand) -> None: ...

    def read_feedback(self) -> dict:
        return {}

    @abstractmethod
    def emergency_stop(self) -> None: ...

    @abstractmethod
    def close(self) -> None: ...


class InterpreterSerial(HardwareInterface):
    def __init__(self, params: HardwareParams, serial_factory=None, install_handlers: bool = True,
                 link_params: LinkParams | None = None):
        self.p = params
        self._factory = serial_factory
        self._ser = None
        self._lock = threading.Lock()
        self._cmd: ActuatorCommand | None = None
        self._last_feed = 0.0
        self._running = False
        self._thread: threading.Thread | None = None
        self._wake = threading.Event()        # send() wakes the TX loop right away
        self.fault: str | None = None
        self.rx_lines: list[str] = []
        self._install = install_handlers
        self.link = LinkMonitor(link_params or LinkParams())
        self._rx_buf = ""
        self._sent: ActuatorCommand | None = None     # last command actually written
        self._sent_emergency = False
        self.telemetry: dict | None = None
        self.telemetry_rx: float | None = None
        self.rx_bad_lines = 0

    # ------------------------------------------------------------ lifecycle
    def open(self) -> None:
        if self._factory is None:
            import serial  # pyserial
            # 1.1: exclusive -> a second process opening the port gets an error
            self._ser = serial.Serial(self.p.port, self.p.baud, timeout=0, exclusive=True)
        else:
            self._ser = self._factory()
        self._write("MODE SERIAL")
        self._write("210 0")
        self._write("211 0")
        if self.link.p.enabled:
            # firmware v3.x default is one JSON snapshot every 100 ms; ask for 50 ms
            # so the heartbeat (0.3 s) and echo (0.25 s) windows hold several samples
            self._write(f"TEL {self.link.p.tel_period_ms}")
            # do not start unless the Interpreter is talking back
            t_end = time.monotonic() + self.link.p.open_timeout_s
            while self.telemetry is None and time.monotonic() < t_end:
                self._drain()
                time.sleep(0.01)
            if self.telemetry is None:
                self._ser.close()
                self._ser = None
                raise RuntimeError(
                    f"Interpreter en {self.p.port} no mandó telemetría en "
                    f"{self.link.p.open_timeout_s:.1f} s; no se arranca")
        self._last_feed = time.monotonic()
        self._running = True
        self._thread = threading.Thread(target=self._loop, name="interpreter-tx", daemon=True)
        self._thread.start()
        if self._install:
            atexit.register(self.emergency_stop)
            for sig in (signal.SIGINT, signal.SIGTERM):
                try:
                    prev = signal.getsignal(sig)

                    def _h(signum, frame, prev=prev):
                        self.emergency_stop()
                        if callable(prev):
                            prev(signum, frame)
                    signal.signal(sig, _h)
                except ValueError:      # not in the main thread
                    pass

    def close(self) -> None:
        self.emergency_stop()
        self._running = False
        if self._thread is not None:
            self._thread.join(timeout=1.0)
        if self._ser is not None:
            try:
                # hand the mode back to the CH4 switch; a tripped watchdog stays latched
                # (still SERIAL with CH4=-100), but the operator can now pick RC on the radio
                self._write("MODE RADIO")
            except Exception:
                pass
            self._ser.close()
        self.link.close()

    # ------------------------------------------------------------ commands
    def send(self, cmd: ActuatorCommand) -> None:
        """Called by the master every control step (also feeds the deadline)."""
        with self._lock:
            if self.fault is None:
                self._cmd = cmd
            self._last_feed = time.monotonic()
        self._wake.set()                      # new command goes out now, not next tick

    def clear_fault(self) -> None:
        """Only an operator call clears a fault (1.7)."""
        with self._lock:
            self.fault = None
            self.link.reset()
            try:
                self._write("210 0")
                self._write("WD 0")           # firmware v3.3+: only this clears a tripped watchdog
            except Exception as exc:          # USB gone: the fault stays
                self.fault = f"serial error: {exc}"

    def read_feedback(self) -> dict:
        """Latest Interpreter telemetry, already interpreted.

        steer_meas_pct / brake_meas_pct are None if that measurement is older
        than LinkParams.fb_stale_ms. age_s is the time since the last JSON line.
        """
        with self._lock:
            tel, t_rx = self.telemetry, self.telemetry_rx
        if tel is None:
            return {}
        fb, tx = tel.get("fb", {}), tel.get("tx", {})
        stale = self.link.p.fb_stale_ms

        def meas(ch):
            f = fb.get(ch) or {}
            e = f.get("edad", -1)
            return f.get("v") if e is not None and 0 <= e <= stale else None

        return {
            "t_feather_ms": tel.get("t"),
            "age_s": None if t_rx is None else time.monotonic() - t_rx,
            "mode": tel.get("modo"),
            "steer_meas_pct": meas("dir"),
            "brake_meas_pct": meas("brk"),
            "applied": {k: tx.get(k) for k in ("dir", "brk", "vel", "en", "emg")},
            "fault": self.fault,
            "raw": tel,
        }

    def emergency_stop(self) -> None:
        with self._lock:
            self.fault = self.fault or "emergency_stop"
            self._cmd = ActuatorMapper.safe_stop()
            self._send_lines(self._cmd, emergency=True)

    # ------------------------------------------------------------ internals
    def _write(self, line: str) -> None:
        if self._ser is not None:
            self._ser.write((line + "\n").encode("ascii"))

    def _send_lines(self, c: ActuatorCommand, emergency: bool = False) -> None:
        self._sent, self._sent_emergency = c, emergency
        try:
            self._write(f"100 {int(c.steer_pct)}")
            self._write(f"200 {int(c.brake_pct)}")
            self._write(f"300 {int(c.throttle_pct)}")
            self._write(f"310 {int(c.enable)}")
            self._write("320 0")                  # forward only
            self._write("330 0")                  # LOW gear: MODE SERIAL copies the RC switch (often high)
            if emergency:
                self._write("210 1")
        except Exception as exc:                  # serial failure -> nothing else we can do
            self.fault = f"serial error: {exc}"

    def _drain(self) -> None:
        """Read what is waiting; keep partial lines until their newline arrives."""
        try:
            n = getattr(self._ser, "in_waiting", 0)
            if not n:
                return
            self._rx_buf += self._ser.read(n).decode("utf-8", "ignore")
        except Exception:
            return
        *lines, self._rx_buf = self._rx_buf.split("\n")
        if len(self._rx_buf) > 8192:           # garbage without newline
            self._rx_buf = ""
        now = time.monotonic()
        for line in lines:
            line = line.strip()
            if not line:
                continue
            tel = parse_line(line)
            if tel is None:
                self.rx_lines.append(line)      # non-telemetry text (OK/ERR replies, debug)
                if line.startswith("{"):
                    self.rx_bad_lines += 1
                self.link.log_text(now, line)
                continue
            self.telemetry, self.telemetry_rx = tel, now
            self.link.on_telemetry(tel, now)
        del self.rx_lines[:-200]

    def _loop(self) -> None:
        period = 1.0 / self.p.send_rate
        while self._running:
            t0 = time.monotonic()
            with self._lock:
                if self.fault is None and t0 - self._last_feed > self.p.deadline:
                    self.fault = "master deadline missed"
                    self._cmd = ActuatorMapper.safe_stop()
                    self._send_lines(self._cmd, emergency=True)
                elif self._cmd is not None:
                    self._send_lines(self._cmd, emergency=self.fault is not None)
                n_before = self.link.n_rx
                self._drain()
                if self.link.p.enabled:
                    now = time.monotonic()
                    why = self.link.check(self._sent, self._sent_emergency, now)
                    if why is not None and self.fault is None:   # 1.7 latched
                        self.fault = why
                        self._cmd = ActuatorMapper.safe_stop()
                        self._send_lines(self._cmd, emergency=True)
                    if self.link.n_rx != n_before:
                        self.link.log(now, self._sent, self._sent_emergency, self.fault, self.telemetry)
            self._wake.wait(max(0.0, period - (time.monotonic() - t0)))
            self._wake.clear()


class SimInterface(HardwareInterface):
    """Passes percent commands to a simulator object with ``apply(cmd, t)``."""

    def __init__(self, simulator):
        self.sim = simulator
        self.last: ActuatorCommand | None = None

    def open(self) -> None:
        pass

    def send(self, cmd: ActuatorCommand) -> None:
        self.last = cmd
        self.sim.apply(cmd)

    def emergency_stop(self) -> None:
        self.send(ActuatorMapper.safe_stop())

    def close(self) -> None:
        pass