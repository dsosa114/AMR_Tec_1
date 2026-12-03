import time

import numpy as np
import pytest

from rebe.control.link_monitor import LinkParams
from rebe.config import load_default_params
from rebe.control import ActuatorMapper, InterpreterSerial
from rebe.ekf import EKF, LinearMeasurement, default_sensor_models
from rebe.frenet import (D, EPSI, NX, S, V, FrenetKinematicModel, StraightPath, body_to_frenet,
                         discretize_zoh, frenet_to_body)
from rebe.mpc import MPCController
from rebe.perception import (CONE, OBSTACLE, CameraDetection, ConeFusion, FusedObject,
                             LaneEstimator, LidarCluster, ObjectMap, cluster_scan)
from rebe.planning import (BehaviorFSM, LatticePlanner, QuinticProfile, State, WorldView,
                           min_lane_change_length)


@pytest.fixture
def P():
    return load_default_params()


def corridor(half=3.5):
    return lambda s: (np.full_like(np.asarray(s, float), -half), np.full_like(np.asarray(s, float), half))


def empty_world(half=3.5, **kw):
    z = np.zeros(0)
    return WorldView(z, z, z, z, [], corridor(half), **kw)


# ------------------------------------------------------------------ Frenet
@pytest.mark.parametrize("kappa", [0.0, 0.15])
def test_jacobians_match_finite_differences(P, kappa):
    m = FrenetKinematicModel(P.vehicle)
    x = np.array([2.0, 0.4, 0.2, 0.8, 0.12, 0.01]); u = np.array([0.1, 0.3])
    lin = m.jacobians(x, u, kappa)
    eps = 1e-6
    for j in range(NX):
        dx = np.zeros(NX); dx[j] = eps
        col = (m.f(x + dx, u, kappa) - m.f(x - dx, u, kappa)) / (2 * eps)
        assert np.allclose(col, lin.A[:, j], atol=1e-7)
    # affine model is exact at the linearization point
    assert np.allclose(lin.A @ x + lin.B @ u + lin.E * kappa + lin.c, m.f(x, u, kappa))


def test_zoh_matches_fine_integration(P):
    m = FrenetKinematicModel(P.vehicle)
    x = np.array([0.0, 0.3, 0.1, 1.0, 0.05, 0.0]); u = np.array([0.1, 0.2])
    lin = m.jacobians(x, u, 0.0)
    Ad, Bd, Ed, cd = discretize_zoh(lin.A, lin.B, lin.E, lin.c, 0.1)
    xl = x.copy()
    for _ in range(1000):
        xl = xl + 1e-4 * (lin.A @ xl + lin.B @ u + lin.c)
    assert np.allclose(Ad @ x + Bd @ u + cd, xl, atol=1e-5)


def test_body_frenet_roundtrip():
    path = StraightPath()
    x_hat = np.array([3.0, 0.5, 0.2, 1.0, 0.0, 0.0])
    s = np.array([5.0, 8.0]); d = np.array([1.0, -2.0])
    b = frenet_to_body(s, d, x_hat, path)
    s2, d2 = body_to_frenet(b, x_hat, path)
    assert np.allclose(s, s2) and np.allclose(d, d2)


# ------------------------------------------------------------------ EKF
def test_ekf_gating_and_custom_H(P):
    ekf = EKF(P, x0=np.array([0, 0, 0, 1.0, 0, 0]))
    sm = default_sensor_models(P)
    assert not ekf.update(sm["encoder"], 25.0, 0.0).accepted          # outlier gated
    custom = LinearMeasurement(np.eye(NX)[[D]], [[0.01]], name="my_lidar_lateral")
    r = ekf.update(custom, 0.3, 0.0)
    assert r.accepted and ekf.x[D] > 0.1


def test_ekf_frame_reset(P):
    ekf = EKF(P, x0=np.array([7.5, 0.4, 0.0, 1.0, 0.0, 0.0]))
    sh = ekf.reset_frame()
    assert sh.s0 == pytest.approx(7.5) and ekf.x[S] == 0.0 and ekf.x[D] == pytest.approx(0.4)
    assert np.allclose(ekf.P[S, 1:], 0.0)


# ------------------------------------------------------------------ perception
def test_cluster_scan_two_cones():
    ang = np.linspace(-0.5, 0.5, 400)
    r = np.full_like(ang, np.inf)
    r[(ang > 0.09) & (ang < 0.11)] = 5.0
    r[(ang > -0.21) & (ang < -0.19)] = 8.0
    cl = cluster_scan(r, ang)
    assert len(cl) == 2 and all(c.extent < 0.5 for c in cl)


def test_fusion_and_lane_offset_sign():
    # cone lines at y = +3.5 and -3.5 in the world; car is 0.5 m LEFT of the centerline
    xs = np.arange(2.0, 12.0, 3.0)
    lidar = [LidarCluster(x, 3.0, 0.25, 6) for x in xs] + [LidarCluster(x, -4.0, 0.25, 6) for x in xs]
    cam = [CameraDetection(np.arctan2(c.y, c.x), CONE) for c in lidar]
    fused = ConeFusion().fuse(cam, lidar)
    assert len(fused) == len(lidar) and all(f.kind == CONE for f in fused)
    fit = LaneEstimator().fit(fused)
    assert fit.center_offset == pytest.approx(0.5, abs=1e-6)
    assert fit.width == pytest.approx(7.0, abs=1e-6)


def test_object_map_forgets_removed_obstacle(P):
    om = ObjectMap(P.perception)
    x = np.array([0, 0, 0, 0, 0, 0.0]); path = StraightPath()
    om.update([FusedObject(6.0, 0.0, OBSTACLE, 0.4, 0.9, 0.05)], 0.0, x, path)
    assert len(om.objects) == 1
    om.update([], 0.5, x, path); assert len(om.objects) == 1
    om.update([], 2.0, x, path); assert len(om.objects) == 0


# ------------------------------------------------------------------ planning
def test_quintic_boundary_conditions():
    q = QuinticProfile(2.0, 8.0, 0.2, 0.05, 0.01, 1.5)
    d, d1, d2, _ = q.eval(np.array([2.0, 10.0, 20.0]))
    assert d[0] == pytest.approx(0.2) and d1[0] == pytest.approx(0.05) and d2[0] == pytest.approx(0.01)
    assert d[1] == pytest.approx(1.5) and d1[1] == pytest.approx(0, abs=1e-9) and d[2] == 1.5


def test_lattice_has_five_and_respects_limits(P):
    lp = LatticePlanner(P.planner, P.vehicle)
    cands = lp.plan(np.array([0, 0, 0, 1.0, 0, 0]), StraightPath(), empty_world(), 0.0)
    assert len(cands) == 5 and cands[2].d_f == 0.0
    for c in cands:
        assert np.max(np.abs(c.plan.kappa)) <= P.vehicle.kappa_max
    L = min_lane_change_length(2.0, P.vehicle.kappa_max, P.vehicle.delta_rate_max,
                               P.vehicle.wheelbase, 1.0, P.planner.eta, P.planner.ds_lc_min)
    assert L >= P.planner.ds_lc_min


def test_close_obstacle_forces_stop(P):
    fsm = BehaviorFSM(P.planner, P.vehicle)
    x = np.array([0, 0, 0, 1.0, 0, 0])
    w = WorldView(np.array([3.0]), np.array([0.0]), np.array([0.4]), np.array([P.planner.r_safe]),
                  [1], corridor(), 0.0, 0.45)
    out = fsm.step(0.0, x, StraightPath(), w, 0.0)
    assert out.state == State.STOP and out.plan.s_stop is not None and out.plan.s_stop < 3.0


def test_far_obstacle_evades(P):
    fsm = BehaviorFSM(P.planner, P.vehicle)
    x = np.array([0, 0, 0, 1.0, 0, 0])
    w = WorldView(np.array([14.0]), np.array([0.0]), np.array([0.4]), np.array([P.planner.r_safe]),
                  [1], corridor(), 0.0, 0.45)
    out = fsm.step(0.0, x, StraightPath(), w, 0.0)
    assert out.state == State.EVADE and out.new_maneuver and abs(out.plan.d_f) > 1.0


def test_safety_radius_is_one_knob(P):
    P.planner.r_safe = 3.0          # huge radius: no candidate can pass -> stop
    fsm = BehaviorFSM(P.planner, P.vehicle)
    w = WorldView(np.array([14.0]), np.array([0.0]), np.array([0.4]), np.array([P.planner.r_safe]),
                  [1], corridor(), 0.0, 0.45)
    out = fsm.step(0.0, np.array([0, 0, 0, 1.0, 0, 0]), StraightPath(), w, 0.0)
    assert out.state == State.STOP


# ------------------------------------------------------------------ MPC
def test_mpc_respects_bounds(P):
    lp = LatticePlanner(P.planner, P.vehicle)
    plan = lp.plan(np.zeros(6), StraightPath(), empty_world(), 0.0)[3].plan
    mpc = MPCController(P.mpc, P.vehicle)
    r = mpc.solve(np.zeros(6), np.zeros(2), StraightPath(), plan, corridor())
    assert r.status.startswith("solved")
    v = P.vehicle
    assert np.all(r.u_pred[:, 0] <= v.delta_max + 1e-4) and np.all(r.u_pred[:, 0] >= v.delta_min - 1e-4)
    assert np.all(r.u_pred[:, 1] <= v.a_max + 1e-4) and np.all(r.u_pred[:, 1] >= v.a_comfort - 1e-4)
    rate = np.abs(r.u_pred[1:, 0] - r.x_pred[1:-1, 3])
    assert np.all(rate <= v.tau_delta * v.delta_rate_max + 1e-4)


# ------------------------------------------------------------------ control
def test_mapping_never_throttle_and_brake(P):
    mp = ActuatorMapper(P.mapping, P.vehicle)
    for a in np.linspace(-2.5, 0.5, 61):
        c = mp.command(0.0, a, 1.0)
        assert not (c.throttle_pct > 0 and c.brake_pct > 0)
        if c.brake_pct > 0:
            assert c.brake_pct >= P.mapping.brake_b0
    for dl in (-0.4, -0.1, 0.0, 0.1, 0.4):
        assert mp.steer_delta(mp.steer_pct(dl)) == pytest.approx(dl, abs=0.01)
    assert mp.steer_pct(0.3) < 55 < mp.steer_pct(-0.3)        # firmware: 0 % = left


class FakeSerial:
    def __init__(self):
        self.lines = []
        self.in_waiting = 0

    def write(self, b):
        self.lines.extend(b.decode().strip().splitlines())

    def read(self, n):
        return b""

    def close(self):
        pass


def test_interpreter_deadline_safe_stop(P):
    P.hardware.deadline = 0.1
    fake = FakeSerial()
    hw = InterpreterSerial(P.hardware, serial_factory=lambda: fake, install_handlers=False, link_params=LinkParams(enabled=False))
    hw.open()
    hw.send(ActuatorMapper(P.mapping, P.vehicle).command(0.0, 0.3, 0.5))
    time.sleep(0.05)
    assert any(l.startswith("300 ") and l != "300 0" for l in fake.lines)
    time.sleep(0.3)                     # master stops feeding
    assert hw.fault == "master deadline missed"
    hw._running = False
    hw._thread.join(timeout=1.0)
    tail = fake.lines[-12:]            # two full command blocks (the sender thread may be mid-block)
    assert "200 100" in tail and "300 0" in tail and "210 1" in tail
    assert not any(l.startswith("300 ") and l != "300 0" for l in tail)
