import numpy as np
import pytest

from rebe.config import load_default_params
from rebe.perception import CONE, OBSTACLE
from rebe.sim import WorldObject, cone_corridor, run


def body_clearance(history, obj, veh):
    out = []
    for t, X, Y, psi, *_ in history:
        c, s = np.cos(psi), np.sin(psi)
        dx, dy = obj.x - X, obj.y - Y
        xb, yb = c * dx + s * dy, -s * dx + c * dy
        qx = np.clip(xb, -veh.l_rear, veh.l_front)
        qy = np.clip(yb, -veh.width / 2, veh.width / 2)
        out.append((t, np.hypot(xb - qx, yb - qy) - obj.radius))
    return np.array(out)


@pytest.fixture
def P():
    return load_default_params()


def test_straight_converges_to_centerline(P):
    m, sim = run(P, cone_corridor(), 30.0, x0=(0.0, 0.4, 0.05))
    H = np.array(sim.history)
    assert abs(H[-1, 2]) < 0.2 and H[-1, 1] > 20.0
    assert all(s.mpc_status.startswith("solved") or s.mpc_status in ("hold", "not_aligned")
               for s in m.log)


def test_evade_static_obstacle_and_return(P):
    obs = WorldObject(18.0, 0.0, 0.4, OBSTACLE)
    objs = cone_corridor() + [obs]
    m, sim = run(P, objs, 45.0)
    H = np.array(sim.history)
    states = {e[3] for e in m.events if e[1] == "state"}
    assert "EVADE" in states and "STOP" not in states
    assert body_clearance(H, obs, P.vehicle)[:, 1].min() >= P.planner.r_safe - 0.05
    cone_clear = min(body_clearance(H, c, P.vehicle)[:, 1].min() for c in objs if c.kind == CONE)
    assert cone_clear >= P.planner.r_safe_cone - 0.05
    assert abs(H[-1, 2]) < 0.3 and H[-1, 1] > 30.0               # back in lane, past it


def test_too_close_obstacle_stops_waits_resumes(P):
    obs = WorldObject(9.0, 0.0, 0.4, OBSTACLE, t_on=5.5, t_off=20.0)
    m, sim = run(P, cone_corridor() + [obs], 32.0)
    H = np.array(sim.history)
    seq = [e[3] for e in m.events if e[1] == "state"]
    assert seq[:3] == ["STOP", "WAIT", "CRUISE"]
    bc = body_clearance(H, obs, P.vehicle)
    present = np.array([obs.present(t) for t in bc[:, 0]])
    assert bc[present, 1].min() > P.planner.r_safe
    t_resume = next(e[0] for e in m.events if e[1] == "state" and e[3] == "CRUISE")
    assert t_resume >= obs.t_off and H[-1, 1] > obs.x                # resumed after removal
