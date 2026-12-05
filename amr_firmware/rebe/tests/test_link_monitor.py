"""Fase 1 sin CAN (1.9): pruebas con un Feather falso que habla por serial.

Casos: telemetría real parseada, enlace sano, Feather mudo al abrir, Feather que
se calla en marcha, eco distinto, emergencia no pedida, servo trabado, falla
enganchada hasta clear_fault, líneas partidas a la mitad.
"""
import dataclasses
import json
import threading
import time

import pytest

from rebe.config import HardwareParams
from rebe.control.hardware import InterpreterSerial
from rebe.control.link_monitor import LinkMonitor, LinkParams, parse_line
from rebe.control.mapping import ActuatorMapper

# línea real capturada del Interpreter (feather_muestra.txt)
REAL = ('{"t":4064659,"modo":"SERIAL","usb":0,"radio":{"vivo":0,"fs":1,"edad":3251608,"ch":[1174,1079,1811,992,172,1811,172,992,992,992,992,992,992,992,992,992]},'
        '"rc":{"dir":55,"vel":0,"brk":100,"en":0,"rev":0,"hg":1,"lock":1},'
        '"tx":{"dir":50,"emg":1,"emgdir":0,"brk":100,"vel":0,"en":0,"rev":0,"hg":1},'
        '"fb":{"dir":{"v":52,"edad":20,"n":220429},"brk":{"v":93,"edad":60,"n":61723},"vel":{"v":0,"edad":4029980,"n":223},'
        '"rele":{"v":0,"edad":-1,"n":0},"rev":{"v":0,"edad":-1,"n":0}},"otros":[],'
        '"sens":{"edad":49,"seq":195},"can":{"ok":1,"rx":529605,"tx":1625248,"txerr":334854},"usbPerdidas":0}')


def cmd(steer=60, brake=0, thr=20, en=1):
    return dataclasses.replace(ActuatorMapper.safe_stop(), steer_pct=steer, brake_pct=brake,
                               throttle_pct=thr, enable=en)


# ------------------------------------------------------------------ Feather falso
class FakeFeather:
    """Imita al Interpreter: aplica líneas 'ID valor' y publica JSON a ~20 Hz."""

    def __init__(self, period=0.05):
        self.tx = {"dir": 50, "emg": 1, "emgdir": 0, "brk": 100, "vel": 0, "en": 0, "rev": 0, "hg": 1}
        self.fb = {"dir": 50.0, "brk": 100.0}
        self.mute = False           # deja de publicar
        self.ignore_steer = False   # no aplica el 100 (eco distinto)
        self.stuck = False          # servo no se mueve
        self.force_emg = False
        self.split = False          # entrega cada línea en dos pedazos
        self.written = []
        self._out = b""
        self._lock = threading.Lock()
        self._next = 0.0
        self.period = period

    # interfaz tipo pyserial
    def write(self, data: bytes):
        for line in data.decode().splitlines():
            self.written.append(line)
            parts = line.split()
            if len(parts) != 2 or not parts[1].lstrip("-").isdigit():
                continue
            k, v = parts[0], int(parts[1])
            key = {"100": "dir", "200": "brk", "300": "vel", "310": "en", "320": "rev", "210": "emg"}.get(k)
            if key == "dir" and self.ignore_steer:
                continue
            if key:
                self.tx[key] = v
        if self.force_emg:
            self.tx["emg"] = 1

    @property
    def in_waiting(self):
        self._tick()
        with self._lock:
            return len(self._out)

    def read(self, n):
        with self._lock:
            out, self._out = self._out[:n], self._out[n:]
        return out

    def close(self):
        pass

    def _tick(self):
        now = time.monotonic()
        if self.mute or now < self._next:
            return
        self._next = now + self.period
        if not self.stuck:
            for ch in ("dir", "brk"):          # el servo sigue al comando
                self.fb[ch] += 0.8 * (self.tx[ch] - self.fb[ch])
        tel = {"t": int(now * 1000), "modo": "SERIAL", "usb": 1, "tx": dict(self.tx),
               "fb": {"dir": {"v": round(self.fb["dir"]), "edad": 20, "n": 1},
                      "brk": {"v": round(self.fb["brk"]), "edad": 7, "n": 1},
                      "vel": {"v": 0, "edad": 4000000, "n": 223}}}
        line = (json.dumps(tel) + "\n").encode()
        with self._lock:
            prev = getattr(self, "_next_half", b"")
            if self.split:                     # resto de la anterior + mitad de esta
                h = len(line) // 2
                self._out += prev + line[:h]
                self._next_half = line[h:]
            else:
                self._out += prev + line
                self._next_half = b""


def run_for(hw, seconds, c):
    t_end = time.monotonic() + seconds
    while time.monotonic() < t_end:
        hw.send(c)
        time.sleep(0.05)


@pytest.fixture
def make(tmp_path):
    made = []

    def _make(fake, **lp):
        hw = InterpreterSerial(HardwareParams(port="fake", baud=115200, send_rate=20.0, deadline=0.2),
                               serial_factory=lambda: fake, install_handlers=False,
                               link_params=LinkParams(**lp))
        made.append(hw)
        return hw
    yield _make
    for hw in made:
        hw._running = False


# ------------------------------------------------------------------ unidad
def test_parse_real_line():
    d = parse_line(REAL)
    assert d["tx"]["dir"] == 50 and d["fb"]["brk"]["v"] == 93
    assert parse_line("100 50") is None and parse_line('{"roto":') is None


def test_monitor_heartbeat_and_latch_times():
    m = LinkMonitor(LinkParams())
    assert m.check(None, False, 0.0).startswith("latido")     # nunca llegó nada
    m.on_telemetry(parse_line(REAL), 1.0)
    # REAL trae tx.emg=1 y brk=100; con paro pedido no hay falla
    assert m.check(ActuatorMapper.safe_stop(), True, 1.1) is None
    assert m.check(ActuatorMapper.safe_stop(), True, 1.31).startswith("latido")


def test_monitor_real_line_is_healthy_for_safe_stop_echo():
    """Con lo que el Feather reporta hoy (dir 52 vs 50, brk 93 vs 100) no hay falla de servo."""
    ss = ActuatorMapper.safe_stop()
    tel = parse_line(REAL)
    # el eco toma los valores reales de safe_stop() (el volante de centro no es 50 en todos los mapas)
    tel["tx"].update(emg=0, dir=int(ss.steer_pct), brk=int(ss.brake_pct),
                     vel=int(ss.throttle_pct), en=int(ss.enable))
    tel["fb"]["dir"]["v"] = int(ss.steer_pct) + 2      # como en la captura: 2 puntos de diferencia
    tel["fb"]["brk"]["v"] = int(ss.brake_pct) - 7      # 93 vs 100
    m = LinkMonitor(LinkParams())
    for i in range(20):
        m.on_telemetry(tel, i * 0.05)
        assert m.check(ss, False, i * 0.05) is None


# ------------------------------------------------------------------ integración
def test_healthy_link_no_fault(make):
    f = FakeFeather()
    hw = make(f)
    hw.open()
    run_for(hw, 1.0, cmd())
    assert hw.fault is None
    fb = hw.read_feedback()
    assert fb["applied"]["dir"] == 60 and abs(fb["steer_meas_pct"] - 60) <= 2
    assert fb["age_s"] < 0.2


def test_mute_on_open_refuses_to_start(make):
    f = FakeFeather()
    f.mute = True
    hw = make(f, open_timeout_s=0.3)
    with pytest.raises(RuntimeError):
        hw.open()


def test_feather_goes_mute_latches_fast(make):
    f = FakeFeather()
    hw = make(f)
    hw.open()
    run_for(hw, 0.4, cmd())
    f.mute = True
    t0 = time.monotonic()
    while hw.fault is None and time.monotonic() - t0 < 2.0:
        hw.send(cmd())
        time.sleep(0.01)
    assert hw.fault and hw.fault.startswith("latido")
    assert time.monotonic() - t0 < 0.5
    assert f.written[-1] == "210 1"                       # paro seguro enviado


def test_echo_mismatch(make):
    f = FakeFeather()
    f.ignore_steer = True
    hw = make(f)
    hw.open()
    run_for(hw, 1.0, cmd(steer=70))
    assert hw.fault and hw.fault.startswith("eco: tx.dir")


def test_unrequested_emergency(make):
    f = FakeFeather()
    hw = make(f)
    hw.open()
    run_for(hw, 0.3, cmd())
    f.force_emg = True
    run_for(hw, 0.8, cmd())
    assert hw.fault and "emergencia" in hw.fault


def test_servo_stuck(make):
    f = FakeFeather()
    f.stuck = True
    hw = make(f)
    hw.open()
    run_for(hw, 1.2, cmd(steer=80))
    assert hw.fault and hw.fault.startswith("servo: fb.dir")


def test_fault_latched_until_clear(make):
    f = FakeFeather()
    hw = make(f)
    hw.open()
    run_for(hw, 0.3, cmd())
    f.mute = True
    run_for(hw, 0.6, cmd())
    assert hw.fault
    f.mute = False
    run_for(hw, 0.6, cmd())
    assert hw.fault, "una falla nunca se limpia sola"
    hw.clear_fault()
    run_for(hw, 0.8, cmd())
    assert hw.fault is None


def test_split_lines_are_reassembled(make):
    f = FakeFeather()
    f.split = True
    hw = make(f)
    hw.open()
    run_for(hw, 1.0, cmd())
    assert hw.fault is None and hw.rx_bad_lines == 0


def test_log_written(make, tmp_path):
    f = FakeFeather()
    log = tmp_path / "link.jsonl"
    hw = make(f, log_path=str(log))
    hw.open()
    run_for(hw, 0.5, cmd())
    hw._running = False
    time.sleep(0.1)
    hw.link.close()
    recs = [json.loads(x) for x in log.read_text().splitlines()]
    assert len(recs) >= 5 and recs[-1]["sent"]["steer_pct"] == 60 and recs[-1]["tel"]["tx"]["dir"] == 60


# ------------------------------------------------------------------ firmware v3.2
def _tel_emg(**extra):
    ss = ActuatorMapper.safe_stop()
    tel = parse_line(REAL)
    tel["tx"].update(emg=1, dir=60, brk=0, vel=20, en=1)
    tel.update(extra)
    return tel


@pytest.mark.parametrize("extra,texto", [
    ({"wd": {"arm": 1, "disp": 1, "edad": 400, "n": 1, "ms": 250}, "sinRadio": 0}, "watchdog"),
    ({"wd": {"arm": 1, "disp": 0, "edad": 20, "n": 0, "ms": 250}, "sinRadio": 1}, "radio RC perdido"),
    ({}, "sin que la Jetson la pidiera"),
])
def test_emergency_reason_from_firmware(extra, texto):
    m = LinkMonitor(LinkParams())
    tel = _tel_emg(**extra)
    why = None
    for i in range(10):
        m.on_telemetry(tel, i * 0.05)
        why = why or m.check(cmd(), False, i * 0.05)
    assert why is not None and texto in why


# ------------------------------------------------------------------ 1.5 con servo real (lento)
def _tel_servo(tx_dir, fb_dir):
    tel = parse_line(REAL)
    tel["tx"].update(emg=0, dir=tx_dir, brk=0, vel=20, en=1)
    tel["fb"]["dir"].update(v=fb_dir, edad=10)
    tel["fb"]["brk"].update(v=0, edad=10)
    return tel


def test_slow_servo_moving_is_not_a_fault():
    """Captura real del banco: 36 -> 75 a ~35 %/s. Antes daba falla a los 0.5 s (falso positivo)."""
    m = LinkMonitor(LinkParams())
    c = cmd(steer=75)
    fb = 36.0
    for i in range(60):                       # 3 s a 20 Hz
        fb = min(75.0, fb + 35.0 * 0.05)
        m.on_telemetry(_tel_servo(75, round(fb)), i * 0.05)
        assert m.check(c, False, i * 0.05) is None


def test_stuck_servo_still_detected():
    m = LinkMonitor(LinkParams())
    c = cmd(steer=75)
    why = None
    for i in range(30):
        fb = min(55.0, 36.0 + 35.0 * 0.05 * i)  # avanza y se atora en 55
        m.on_telemetry(_tel_servo(75, round(fb)), i * 0.05)
        why = why or m.check(c, False, i * 0.05)
    assert why and why.startswith("servo: fb.dir") and "sin avanzar" in why