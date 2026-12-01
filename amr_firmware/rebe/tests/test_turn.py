import math

import numpy as np
import pytest

from rebe.config import load_default_params
from rebe.frenet import TurnPath
from rebe.perception import OBSTACLE
from rebe.planning import CornerContext, CornerDetector, TurnDesigner
from rebe.sim import WorldObject, l_corner, run, t_junction


@pytest.fixture
def P():
    return load_default_params()


def body_clearance(history, objs, veh):
    best = np.inf
    for o in objs:
        for t, X, Y, psi, *_ in history:
            if not o.present(t):
                continue
            c, s = math.cos(psi), math.sin(psi)
            dx, dy = o.x - X, o.y - Y
            xb, yb = c * dx + s * dy, -s * dx + c * dy
            qx = np.clip(xb, -veh.l_rear, veh.l_front)
            qy = np.clip(yb, -veh.width / 2, veh.width / 2)
            best = min(best, math.hypot(xb - qx, yb - qy) - o.radius)
    return best


# ------------------------------------------------------------------ geometry
@pytest.mark.parametrize("direction", [1, -1])
def test_turn_path_geometry(direction):
    p = TurnPath(4.0, 1.5, direction, l_in=3.0, l_out=10.0)
    assert p.psi(p.length) == pytest.approx(direction * math.pi / 2, abs=1e-9)
    # curvature is continuous (clothoids): no jumps between samples
    s = np.linspace(0, p.length, 4000)
    assert np.max(np.abs(np.diff(p.kappa(s)))) < 1e-2
    # exit straight lies on the line x = l_in + T (the IP of the two tangents)
    T = TurnPath.tangent_length(4.0, 1.5)
    xs, _ = p.point(np.linspace(p.s_turn_end, p.length, 5))
    assert np.allclose(xs, 3.0 + T, atol=1e-3)
    # pure-arc limit: T = R
    assert TurnPath.tangent_length(4.0, 1e-6) == pytest.approx(4.0, abs=1e-4)


def test_turn_path_projection_roundtrip():
    p = TurnPath(3.5, 1.2, 1, l_in=2.0, l_out=8.0)
    s = np.array([0.5, 3.0, 5.0, 7.0, 12.0]); d = np.array([0.4, -0.6, 0.8, -0.3, 0.2])
    x, y, _ = p.to_local(s, d)
    s2, d2 = p.from_local(x, y)
    assert np.allclose(s, s2, atol=1e-6) and np.allclose(d, d2, atol=1e-6)


# ------------------------------------------------------------------ detection
def _ctx(objs, xv=14.0, width=7.0):
    pts = np.array([[o.x, o.y] for o in objs])
    return CornerContext(pts, list(range(len(objs))), (xv, 0.0, 0.0), 0.0, width, 25.0, 0.96)


@pytest.mark.parametrize("direction", [1, -1])
def test_detector_l_corner(P, direction):
    est = CornerDetector(P.turn).detect(_ctx(l_corner(direction, exit_width=6.0, x_wall=30.0)))
    assert est.status == "ok" and est.direction == direction
    assert est.s_wall == pytest.approx(30.0, abs=0.01)
    assert est.exit_width == pytest.approx(6.0, abs=0.01)
    assert est.x_exit == pytest.approx(27.0, abs=0.01)


def test_detector_t_junction_is_ambiguous(P):
    est = CornerDetector(P.turn).detect(_ctx(t_junction()))
    assert est.status == "ambiguous" and est.direction == 0


def test_detector_ignores_straight_corridor(P):
    from rebe.sim import cone_corridor
    assert CornerDetector(P.turn).detect(_ctx(cone_corridor())).status == "none"


def test_designer_five_radii_and_clearance(P):
    det = CornerDetector(P.turn)
    objs = l_corner(1)
    est = det.detect(_ctx(objs))
    des = TurnDesigner(P.turn, P.vehicle)
    ox = np.array([o.x for o in objs]); oy = np.array([o.y for o in objs])
    cands, best = des.design(est, (14.0, 0.0, 0.0),
                             (ox, oy, np.full(len(objs), 0.15), np.full(len(objs), P.planner.r_safe_cone)), 1.0)
    assert len(cands) == P.turn.n_radii and best is not None and best.feasible
    R_min = P.vehicle.wheelbase / math.tan(P.vehicle.delta_max)
    assert min(c.radius for c in cands) >= R_min
    assert best.path.psi(best.path.length) == pytest.approx(math.pi / 2)


# ------------------------------------------------------------------ closed loop
@pytest.mark.parametrize("direction", [1, -1])
def test_closed_loop_l_corner(P, direction):
    objs = l_corner(direction, exit_width=6.0, x_wall=30.0)
    m, sim = run(P, objs, 55.0)
    H = np.array(sim.history)
    starts = [e for e in m.events if e[1] == "turn_start"]
    ends = [e for e in m.events if e[1] == "turn_end"]
    assert len(starts) == 1 and starts[0][2] == direction and len(ends) == 1
    # s = 0 at the start of the routine
    t0 = starts[0][0]
    st = next(s for s in m.log if s.t >= t0 and s.state == "TURN")
    assert abs(st.x[0]) < 0.3
    # ends on the exit centerline (x = 27) heading +-90 deg, clear of every cone
    assert H[-1, 1] == pytest.approx(27.0, abs=0.3)
    assert H[-1, 3] == pytest.approx(direction * math.pi / 2, abs=0.1)
    assert direction * H[-1, 2] > 8.0
    assert body_clearance(H, objs, P.vehicle) > P.planner.r_safe_cone


def test_t_junction_stops_before_wall(P):
    objs = t_junction()
    m, sim = run(P, objs, 40.0)
    H = np.array(sim.history)
    assert not [e for e in m.events if e[1] == "turn_start"]
    assert m.state.value == "WAIT" and H[-1, 4] < 0.05
    assert body_clearance(H, objs, P.vehicle) > P.planner.r_safe_cone


def test_obstacle_in_turn_stops_and_resumes(P):
    obs = WorldObject(26.0, 3.0, 0.4, OBSTACLE, t_on=24.0, t_off=40.0)
    objs = l_corner(1) + [obs]
    m, sim = run(P, objs, 70.0)
    H = np.array(sim.history)
    seq = [e[3] for e in m.events if e[1] == "state"]
    i = seq.index("TURN")
    assert seq[i:i + 4] == ["TURN", "STOP", "WAIT", "TURN"]
    assert body_clearance(H, [obs], P.vehicle) > P.planner.r_safe
    assert H[-1, 1] == pytest.approx(27.0, abs=0.3) and H[-1, 2] > 8.0
