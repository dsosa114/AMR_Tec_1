"""Fase 1 sin CAN: 1.2 (volante medido al Master) y 1.6 (latido B -> A)."""
import time

import pytest

from rebe.config import load_default_params
from rebe.control.heartbeat import HeartbeatMonitor, HeartbeatReceiver, HeartbeatSender
from rebe.control.master import MasterController
from rebe.frenet import V
from rebe.sim import cone_corridor, run


# ------------------------------------------------------------------ 1.6 receptor UDP
def test_heartbeat_receiver_alive_then_stale():
    rx = HeartbeatReceiver(port=0, timeout_s=0.3, host="127.0.0.1")
    try:
        assert rx.stale() and rx.age() is None          # nunca llegó nada
        tx = HeartbeatSender("127.0.0.1", rx.port)
        for _ in range(5):
            tx.beat()
            time.sleep(0.05)
        time.sleep(0.05)
        assert not rx.stale() and rx.received >= 4
        time.sleep(0.4)                                  # B se calla
        assert rx.stale()
        tx.close()
    finally:
        rx.close()


def test_heartbeat_ignores_garbage_and_counts_lost():
    rx = HeartbeatReceiver(port=0, timeout_s=0.3, host="127.0.0.1")
    try:
        import socket
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.sendto(b"basura", ("127.0.0.1", rx.port))
        time.sleep(0.1)
        assert rx.received == 0
        s.sendto(b"HB 1 0", ("127.0.0.1", rx.port))
        s.sendto(b"HB 4 0", ("127.0.0.1", rx.port))
        time.sleep(0.15)
        assert rx.received == 2 and rx.lost == 2
        s.close()
    finally:
        rx.close()


def test_perception_json_from_jetson_b_is_the_heartbeat():
    """El formato real de jetson_vision_emisor.py cuenta como latido y se entrega a on_packet."""
    import json, socket
    got = []
    rx = HeartbeatReceiver(port=0, timeout_s=0.3, host="127.0.0.1", on_packet=got.append)
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        for seq in (10, 11, 13):
            msg = {"src": "jetson_b", "seq": seq, "latency": 0.04, "camera": [], "vo": {"v": 0.0, "w": 0.0}}
            s.sendto(json.dumps(msg).encode(), ("127.0.0.1", rx.port))
        time.sleep(0.15)
        assert not rx.stale() and rx.received == 3 and rx.lost == 1
        assert [d["seq"] for d in got] == [10, 11, 13]
        s.close()
    finally:
        rx.close()


def test_monitor_fed_by_existing_perception_thread():
    hb = HeartbeatMonitor(timeout_s=0.3)
    assert hb.stale()
    hb.feed(1)
    assert not hb.stale()
    time.sleep(0.35)
    assert hb.stale()


# ------------------------------------------------------------------ 1.6 en el Master
class SimClockHB:
    """Latido falso ligado al tiempo de simulación: B se apaga en t_off."""

    def __init__(self, sim, t_off):
        self.sim, self.t_off = sim, t_off

    def stale(self):
        return self.sim.t >= self.t_off

    def age(self):
        return max(0.0, self.sim.t - self.t_off)


def test_master_brakes_when_jetson_b_goes_silent():
    t_off = 10.0

    def cb(m, sim, st):
        if m.heartbeat is None:
            m.heartbeat = SimClockHB(sim, t_off)

    m, sim = run(load_default_params(), cone_corridor(), 30.0, on_step=cb)
    before = [s for s in m.log if s.t < t_off]
    after = [s for s in m.log if s.t >= t_off + 0.2]
    assert all(s.mpc_status != "perception_stale" for s in before)
    assert any(s.cmd is not None and s.cmd.throttle_pct > 0 for s in before), "debía ir avanzando"
    assert after and all(s.mpc_status == "perception_stale" for s in after)
    assert all(s.cmd.throttle_pct == 0 for s in after)
    assert any(e[1] == "perception_stale" for e in m.events)
    assert m.log[-1].x[V] < 0.1, "el auto debe quedar detenido"


def test_perception_stale_is_latched_until_rearm():
    class HB:
        dead = True
        def stale(self): return self.dead
        def age(self): return 1.0

    hb = HB()

    def cb(m, sim, st):
        if m.heartbeat is None:
            m.heartbeat = hb
        if sim.t > 5.0:
            hb.dead = False                 # B vuelve, pero no se limpia sola
    m, _ = run(load_default_params(), cone_corridor(), 9.0, on_step=cb)
    assert any(e[1] == "perception_stale" for e in m.events)
    assert m._perception_stale and m.log[-1].mpc_status == "perception_stale"
    m.rearm()
    assert not m._perception_stale


# ------------------------------------------------------------------ 1.2 volante medido
class FeedbackHW:
    def __init__(self):
        self.fb = {}
        self.sent = []

    def send(self, cmd):
        self.sent.append(cmd)

    def read_feedback(self):
        return self.fb

    def emergency_stop(self):
        pass


def test_steering_feedback_reaches_master_once_per_sample():
    hw = FeedbackHW()
    m = MasterController(load_default_params(), hw)
    calls = []
    m.on_steering_feedback = lambda pct, t: calls.append((pct, t))

    m.step(0.0)                                         # sin telemetría: nada
    assert calls == []
    hw.fb = {"t_feather_ms": 1000, "age_s": 0.02, "steer_meas_pct": 52, "raw": {"fb": {"dir": {"edad": 20}}}}
    m.step(0.1)
    m.step(0.2)                                         # misma muestra: no se repite
    assert len(calls) == 1 and calls[0][0] == 52.0
    assert 0.0 <= calls[0][1] <= 0.1                    # tiempo corregido por la latencia
    hw.fb = {"t_feather_ms": 1050, "age_s": 0.0, "steer_meas_pct": None, "raw": {}}
    m.step(0.3)                                         # medición vieja (None): se ignora
    assert len(calls) == 1
    hw.fb = {"t_feather_ms": 1100, "age_s": 0.0, "steer_meas_pct": 60, "raw": {}}
    m.step(0.4)
    assert len(calls) == 2 and calls[1] == (60.0, 0.4)


def test_steering_feedback_pulls_ekf_delta_when_close():
    """Ruedas en el aire con el servo siguiendo: medición 3 puntos fuera del centro."""
    from rebe.frenet import DELTA
    hw = FeedbackHW()
    m = MasterController(load_default_params(), hw)
    target = m.mapper.steer_delta(58)
    for k in range(20):
        hw.fb = {"t_feather_ms": 1000 + 50 * k, "age_s": 0.0, "steer_meas_pct": 58, "raw": {}}
        m.step(0.05 * k)
    assert m.ekf.stats["steering_fb"]["accepted"] > 0
    assert abs(m.ekf.x[DELTA] - target) < 0.5 * abs(target), "el EKF debe acercarse al volante medido"
    assert not any(e[1] == "steering_fb_gated" for e in m.events)


def test_large_steering_mismatch_is_gated_and_reported():
    """Volante 25 puntos fuera de lo esperado: el EKF no se deja jalar, pero se avisa."""
    hw = FeedbackHW()
    m = MasterController(load_default_params(), hw)
    for k in range(20):
        hw.fb = {"t_feather_ms": 1000 + 50 * k, "age_s": 0.0, "steer_meas_pct": 30, "raw": {}}
        m.step(0.05 * k)
    assert m.ekf.stats["steering_fb"]["rejected"] > 0
    ev = [e for e in m.events if e[1] == "steering_fb_gated"]
    assert len(ev) == 1, "un solo aviso mientras dure el rechazo"