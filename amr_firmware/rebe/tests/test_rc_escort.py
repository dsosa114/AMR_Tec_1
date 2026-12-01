import importlib.util
import json
import math
import subprocess
import sys
import time
from pathlib import Path

import numpy as np
import pytest

from rebe.config import load_default_params
from rebe.control import ActuatorMapper, CanBusMonitor, decode_frame, parse_interpreter_debug
from rebe.perception import CONE, OBSTACLE, EscortFilter, FusedObject
from rebe.sim import SimConfig, WorldObject, cone_corridor, run

ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture
def P():
    return load_default_params()


def _load(name):
    sys.path.insert(0, str(ROOT / "examples"))
    spec = importlib.util.spec_from_file_location(name, ROOT / "examples" / f"{name}.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


# ------------------------------------------------------------------ CAN / RC
def test_decode_frames():
    assert decode_frame(0x100, b"\x37") == ("steer_pct", 55)
    assert decode_frame(0x201, b"\x28") == ("brake_fb_pct", 40)
    assert decode_frame(0x210, b"\x01") == ("emerg_drive", 1)
    assert decode_frame(0x123, b"\x01") is None


def test_can_monitor_virtual_bus():
    can = pytest.importorskip("can")
    tx = can.Bus(interface="virtual", channel="amr_test", receive_own_messages=False)
    rx = can.Bus(interface="virtual", channel="amr_test")
    mon = CanBusMonitor(bus=rx).start()
    for i, v in [(0x100, 30), (0x200, 0), (0x300, 45), (0x310, 1), (0x101, 33), (0x7FF, 1)]:
        tx.send(can.Message(arbitration_id=i, data=[v], is_extended_id=False))
    t_end = time.time() + 2.0
    while mon.frames < 5 and time.time() < t_end:
        time.sleep(0.02)
    mon.stop(); tx.shutdown()
    st = mon.state
    assert st.get("steer_pct") == 30 and st.get("throttle_pct") == 45 and st.get("steer_fb_pct") == 33
    assert mon.unknown == 1


def test_interpreter_debug_line():
    d = parse_interpreter_debug("CH1=992 CH7=172 | DIR=40 FB=41(ON) | VEL=120 BRK=0% | F-LO | EN=1 | RC | RX=9")
    assert d["steer_pct"] == 40 and d["throttle_pct"] == 60 and d["steer_fb_pct"] == 41 and d["mode"] == "RC"
    d = parse_interpreter_debug("CH1=172 CH7=172 | DIR=55 FB=0(--) | VEL=0 BRK=80% [LOCK] | F-LO | EN=0 | RC | RX=9")
    assert d["brake_pct"] == 80 and d["enable"] == 0 and "steer_fb_pct" not in d
    assert parse_interpreter_debug("OK MODE RC") is None


def test_inverse_map_roundtrip(P):
    mp = ActuatorMapper(P.mapping, P.vehicle)
    for dl, a, v in [(0.2, 0.3, 1.0), (-0.15, -1.2, 1.0), (0.0, 0.4, 0.5)]:
        c = mp.command(dl, a, v)
        d2, a2 = mp.inverse(c.steer_pct, c.brake_pct, c.throttle_pct, v)
        assert d2 == pytest.approx(dl, abs=0.01)
        assert a2 == pytest.approx(a, abs=0.06)


def test_extrinsics_from_urdf(tmp_path):
    from rebe.config.urdf import extrinsics_from_urdf
    urdf = tmp_path / "amr.urdf"
    urdf.write_text("""<robot name="amr">
      <link name="base_link"/><link name="chassis"/><link name="zed_camera_link"/>
      <joint name="j1" type="fixed"><parent link="base_link"/><child link="chassis"/>
        <origin xyz="0.5 0 0.3" rpy="0 0 0"/></joint>
      <joint name="j2" type="fixed"><parent link="chassis"/><child link="zed_camera_link"/>
        <origin xyz="1.1 0.2 0.9" rpy="0 0.1 0.05"/></joint>
    </robot>""")
    e = extrinsics_from_urdf(str(urdf), "zed_camera_link")
    assert (e.x, e.y) == pytest.approx((1.6, 0.2)) and e.yaw == pytest.approx(0.05, abs=1e-6)
    e2 = extrinsics_from_urdf(str(urdf), "zed_camera_link", base_in_rear_axle=(0.7, 0.0, 0.0))
    assert e2.x == pytest.approx(2.3)


# ------------------------------------------------------------------ escort
def _obj(x, y, kind=OBSTACLE, r=0.3):
    return FusedObject(x, y, kind, r, 0.9, 0.05)


def test_escort_split(P):
    f = EscortFilter(P.escort, P.vehicle)
    beside_left = _obj(0.8, P.vehicle.width / 2 + 0.3 + 0.8)        # 0.8 m from the body side
    in_front = _obj(3.0, 0.0)
    cone_beside = _obj(0.5, -1.5, kind=CONE, r=0.15)
    others, esc, tr = f.split([beside_left, in_front, cone_beside], 0.0)
    assert [e.side for e in esc] == ["left"] and in_front in others and cone_beside in others and not tr
    assert f.status.present["left"] and not f.status.present["right"]
    lim = f.constraints()
    assert lim["right"] == np.inf and lim["left"] == pytest.approx(max(0.8 - 0.5, 0.2), abs=0.02)
    # in a LEFT turn the same person is on the inner side and too close -> transient obstacle
    _, esc, tr = f.split([beside_left], 0.1, turn_direction=1)
    assert not esc and len(tr) == 1
    # ... in a RIGHT turn it is on the outer side, gap 0.8 >= 0.8 -> still an escort
    _, esc, tr = f.split([beside_left], 0.2, turn_direction=-1)
    assert len(esc) == 1 and not tr


def _escort_run(P, enabled):
    P.escort.enabled = enabled
    person = WorldObject(0, 0, 0.3, OBSTACLE, follow=(0.8, P.vehicle.width / 2 + 0.9))      # left, walks with the car
    objs = cone_corridor() + [WorldObject(18.0, 0.0, 0.4, OBSTACLE), person]
    return run(P, objs, 40.0, cfg=SimConfig(lidar_fov_half_angle=np.pi, lidar_range=12.0))


def test_escort_does_not_stop_the_car_and_blocks_lane_change_toward_it(P):
    m, sim = _escort_run(P, True)
    H = np.array(sim.history)
    states = [e[3] for e in m.events if e[1] == "state"]
    assert "STOP" not in states and "WAIT" not in states
    evades = [e for e in m.events if e[1] == "maneuver" and e[2] == "EVADE"]
    assert evades and all(e[3] < 0 for e in evades)          # away from the person (right)
    assert H[-1, 1] > 30.0                                    # drove past the obstacle
    assert not [o for o in m.objects.objects if o.kind == OBSTACLE and abs(o.y) > 1.0 and o.x > 25]


def test_without_escort_filter_the_person_stops_the_car(P):
    m, sim = _escort_run(P, False)
    assert "WAIT" in [e[3] for e in m.events if e[1] == "state"]
    assert np.array(sim.history)[-1, 1] < 10.0


def test_person_in_front_is_an_obstacle(P):
    person = WorldObject(0, 0, 0.3, OBSTACLE, follow=(4.5, 0.0))       # walks AHEAD of the car
    m, sim = run(P, cone_corridor() + [person], 15.0,
                 cfg=SimConfig(lidar_fov_half_angle=np.pi, lidar_range=12.0))
    assert not m.escort.status.present["left"] and not m.escort.status.present["right"]
    assert {"STOP", "EVADE"} & {e[3] for e in m.events if e[1] == "state"}


# ------------------------------------------------------------------ RC shadow script
def test_rc_shadow_replay(tmp_path):
    raw = tmp_path / "raw.jsonl"
    subprocess.run([sys.executable, str(ROOT / "examples" / "generar_log_sintetico.py"), str(raw)],
                   check=True, capture_output=True)
    rc = _load("prueba_sombra_rc")
    ps = sys.modules["prueba_sombra"]

    class Args:
        camara, lidar = "virtual", "ninguno"
    Args.rc = "can"
    ses = rc.correr_replay(ps.construir_parametros(), raw, Args, tmp_path / "out")
    rc.reporte_rc(ses)
    res = json.loads((tmp_path / "out" / "resumen.json").read_text())
    assert res["comandos_transmitidos"] == 0
    assert res["rc"]["pasos_con_datos_rc"] > 0.95 * res["pasos"]
    assert res["ekf"]["steering_fb"]["accepted"] > 500                  # 0x101 reaches the EKF
    assert res["rc"]["direccion_correlacion"] > 0.4
    assert (tmp_path / "out" / "rc.csv").exists()
    txt = rc.tablero(ses, None, ses.master.log[-1].t)
    assert "CONTROL REMOTO" in txt and "SISTEMA" in txt and "NO SE ENVÍA" in txt


def test_vision_sender_message_format():
    em = _load("jetson_vision_emisor")
    from rebe.perception import zed_objects_to_detections

    class Sock:
        def sendto(self, b, addr):
            self.msg, self.addr = json.loads(b.decode()), addr
    s = Sock()
    dets = zed_objects_to_detections(np.array([[5.0, 1.0, 0.2]]), ["cone"], [90], 0.0)
    em.enviar(s, "10.0.0.1", 7, 0.04, dets, {"v": 1.0, "w": 0.0})
    m = s.msg
    assert s.addr == ("10.0.0.1", em.PUERTO_UDP) and m["seq"] == 7 and m["latency"] == 0.04
    c = m["camera"][0]
    assert c["range"] == pytest.approx(math.hypot(5, 1), abs=1e-3) and c["confidence"] == 0.9
    assert c["bearing"] == pytest.approx(math.atan2(1, 5), abs=1e-4)


@pytest.mark.parametrize("side,completes", [(-1, True), (1, False)])
def test_escort_during_left_turn(P, side, completes):
    """Outer side (right) at 1.0 m: the turn completes. Inner side (left) at 1.0 m < 1.5 m: stop."""
    from rebe.sim import l_corner
    person = WorldObject(0, 0, 0.3, OBSTACLE, follow=(0.8, side * (P.vehicle.width / 2 + 0.3 + 1.0)))
    m, sim = run(P, l_corner(1) + [person], 50.0,
                 cfg=SimConfig(lidar_fov_half_angle=np.pi, lidar_range=12.0))
    ended = any(e[1] == "turn_end" for e in m.events)
    assert ended == completes
    if not completes:
        assert m.state.value in ("STOP", "WAIT")
