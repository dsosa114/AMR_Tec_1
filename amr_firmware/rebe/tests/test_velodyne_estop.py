import importlib.util
import json
import math
import queue
import socket
import subprocess
import sys
import threading
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from rebe.config import load_default_params
from rebe.frenet import Extrinsics
from rebe.perception.velodyne import (CloudFilter, Vlp16Assembler, decode_vlp16_packet,
                                      encode_vlp16_packet, pointcloud2_to_xyz)
from rebe.sim import SimConfig, cone_corridor, run

ROOT = Path(__file__).resolve().parents[1]


@pytest.fixture
def P():
    return load_default_params()


# ------------------------------------------------------------------ VLP-16
def test_vlp16_decode_geometry():
    x, y, z, az = decode_vlp16_packet(encode_vlp16_packet([[10.0] * 32] * 12, [0.4 * b for b in range(12)]))
    assert x.size == 384
    # laser 1 = +1 deg elevation, laser 0 = -15 deg (first firing of block 0, azimuth 0)
    assert z[1] == pytest.approx(10 * math.sin(math.radians(1)), abs=2e-3)
    assert z[0] == pytest.approx(10 * math.sin(math.radians(-15)), abs=2e-3)
    assert y[0] == pytest.approx(0.0, abs=1e-6) and x[0] > 9.0
    # azimuth grows clockwise: 90 deg is on the RIGHT (y < 0) like the ROS driver
    x, y, *_ = decode_vlp16_packet(encode_vlp16_packet([[5.0] * 32] * 12, [90 + 0.4 * b for b in range(12)]))
    assert y[1] == pytest.approx(-5 * math.cos(math.radians(1)), abs=2e-3) and abs(x[1]) < 1e-3
    assert decode_vlp16_packet(b"\x00" * 100) is None


def test_vlp16_assembler_returns_full_rotation():
    asm = Vlp16Assembler()
    out = None
    n_packets = 0
    for k in range(80):                                   # 80 packets x 12 blocks x 0.4 deg > 360 deg
        az = [(k * 12 + b) * 0.4 % 360 for b in range(12)]
        r = asm.add(encode_vlp16_packet([[8.0] * 32] * 12, az))
        n_packets += 1
        if r is not None:
            out = r
            break
    assert out is not None and out.shape[1] == 3 and len(out) >= 70 * 384


def test_cloud_filter_removes_ground_and_own_body(P):
    rng = np.random.default_rng(0)
    ground = np.column_stack([rng.uniform(2, 15, 400), rng.uniform(-5, 5, 400), np.full(400, -1.2)])
    cone = np.column_stack([6 + rng.normal(0, .03, 30), rng.normal(0, .03, 30), rng.uniform(-1.1, -0.6, 30)])
    body = np.column_stack([rng.uniform(-1.8, -0.2, 60), rng.uniform(-0.5, 0.5, 60), np.full(60, -0.5)])
    cl = CloudFilter(lidar_height=1.2).clusters(np.vstack([ground, cone, body]), Extrinsics(1.7, 0, 0), P.vehicle)
    assert len(cl) == 1 and cl[0].x == pytest.approx(6.0, abs=0.1) and abs(cl[0].y) < 0.1


def test_pointcloud2_parsing():
    pts = np.array([(1.0, 2.0, 3.0, 7.0), (np.nan, 0, 0, 1.0), (4.0, 5.0, -6.0, 2.0)], np.float32)
    msg = SimpleNamespace(fields=[SimpleNamespace(name=n, offset=4 * i) for i, n in enumerate("xyzi")],
                          point_step=16, width=3, height=1, data=pts.tobytes())
    xyz = pointcloud2_to_xyz(msg)
    assert xyz.shape == (2, 3) and np.allclose(xyz[1], [4, 5, -6])


def test_velodyne_udp_thread_end_to_end(P):
    """Loopback: VLP-16 packets -> hilo_velodyne -> 'lidar' event with the cone cluster."""
    sys.path.insert(0, str(ROOT / "examples"))
    spec = importlib.util.spec_from_file_location("prueba_sombra_rc", ROOT / "examples" / "prueba_sombra_rc.py")
    rc = importlib.util.module_from_spec(spec); spec.loader.exec_module(rc)
    s = socket.socket(); s.bind(("127.0.0.1", 0)); port = s.getsockname()[1]; s.close()
    rc.PUERTO_VELODYNE = port
    cola, alto = queue.Queue(), threading.Event()
    filtro = rc.filtro_nube(P)
    th = threading.Thread(target=rc.hilo_velodyne, args=(cola, time.monotonic(), alto, filtro), daemon=True)
    th.start(); time.sleep(0.2)
    tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    lidar_h = rc.ps.LIDAR_ALTURA
    for k in range(80):
        az = [(k * 12 + b) * 0.4 % 360 for b in range(12)]
        dist = []
        for b in range(12):
            a = az[b] % 360
            # a "wall" of returns at 7 m only between azimuth 359 and 1 deg (straight ahead),
            # elevation +1 deg ring only (laser 1 -> index 1 and 17), everything else no return
            d = [0.0] * 32
            if a > 359.0 or a < 1.0:
                d[1] = d[17] = 7.0
            dist.append(d)
        tx.sendto(encode_vlp16_packet(dist, az), ("127.0.0.1", port))
        time.sleep(0.002)
    t_end = time.time() + 3.0
    ev = None
    while time.time() < t_end and ev is None:
        try:
            ev = cola.get(timeout=0.2)
        except queue.Empty:
            pass
    alto.set()
    assert ev is not None and ev[1] == "lidar"
    # ring at +1 deg, 7 m: z = 0.12 m above the lidar -> inside the height slice
    cl = ev[2]["lidar"]
    assert len(cl) == 1 and cl[0]["x"] == pytest.approx(7.0, abs=0.1) and abs(cl[0]["y"]) < 0.15


# ------------------------------------------------------------------ physical stop
def test_physical_stop_latches_no_surge_and_rearm(P):
    rearm_t = 22.0

    def cb(m, sim, st):
        if st.t >= rearm_t and m.estop.latched:
            m.rearm()
    m, sim = run(P, cone_corridor(), 35.0, cfg=SimConfig(estop_on=10.0, estop_off=14.0), on_step=cb)
    H = np.array(sim.history)
    det = [e for e in m.events if e[1] == "physical_stop"]
    assert len(det) == 1 and 10.0 < det[0][0] < 13.0
    released = (H[:, 0] > 14.5) & (H[:, 0] < rearm_t)
    assert H[released, 4].max() < 0.05                # button released: the car does NOT move
    assert all(s.cmd.throttle_pct == 0 for s in m.log if 13.0 < s.t < rearm_t)
    assert H[-1, 4] > 0.7                              # after the operator re-arms, it drives again


def test_no_false_physical_stop_in_normal_driving(P):
    from rebe.perception import OBSTACLE
    from rebe.sim import WorldObject, l_corner
    for objs, T in ((cone_corridor() + [WorldObject(9, 0, 0.4, OBSTACLE, t_on=5.5, t_off=20)], 32),
                    (l_corner(1), 50)):
        m, _ = run(load_default_params(), objs, T)
        assert not [e for e in m.events if e[1] == "physical_stop"]


def test_rc_shadow_warns_physical_stop(tmp_path):
    raw = tmp_path / "raw.jsonl"
    subprocess.run([sys.executable, str(ROOT / "examples" / "generar_log_sintetico.py"), str(raw),
                    "--paro", "12", "16"], check=True, capture_output=True)
    sys.path.insert(0, str(ROOT / "examples"))
    spec = importlib.util.spec_from_file_location("prueba_sombra_rc", ROOT / "examples" / "prueba_sombra_rc.py")
    rc = importlib.util.module_from_spec(spec); spec.loader.exec_module(rc)

    class Args:
        camara, lidar, rc = "virtual", "ninguno", "can"
    ses = rc.correr_replay(rc.ps.construir_parametros(), raw, Args, tmp_path / "out")
    ev = [e for e in ses.master.events if e[1] == "posible_paro_fisico"]
    assert len(ev) == 1 and 12.0 < ev[0][0] < 15.5
    assert not [e for e in ses.master.events if e[1] == "physical_stop"]    # master latch off in shadow
