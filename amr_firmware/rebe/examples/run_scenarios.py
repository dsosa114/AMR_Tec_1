"""
Closed-loop demo: cone corridor, (1) straight with initial offset, (2) evade a
static obstacle, (3) obstacle too close to evade -> stop, wait, resume.

    python examples/run_scenarios.py            # writes scenarios.png
"""
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from rebe.config import load_default_params          # noqa: E402
from rebe.perception import CONE, OBSTACLE           # noqa: E402
from rebe.sim import WorldObject, cone_corridor, run  # noqa: E402

COL = {"CRUISE": "#2a6fdb", "EVADE": "#e08a00", "STOP": "#c0392b", "WAIT": "#7f8c8d"}


def main(out="scenarios.png"):
    P = load_default_params()
    scen = [
        ("Straight, starts 0.4 m off center", cone_corridor(), 30.0, (0.0, 0.4, 0.05)),
        ("Static obstacle: evade and return",
         cone_corridor() + [WorldObject(18.0, 0.0, 0.4, OBSTACLE)], 45.0, (0.0, 0.0, 0.0)),
        ("Obstacle appears 4 m ahead (t=5.5 s), removed at t=20 s: stop, wait, resume",
         cone_corridor() + [WorldObject(9.0, 0.0, 0.4, OBSTACLE, t_on=5.5, t_off=20.0)], 32.0,
         (0.0, 0.0, 0.0)),
    ]
    fig, axes = plt.subplots(len(scen), 2, figsize=(14, 3.6 * len(scen)),
                             gridspec_kw={"width_ratios": [2.2, 1]})
    for row, (title, objs, T, x0) in zip(axes, scen):
        m, sim = run(P, objs, T, x0=x0)
        H = np.array(sim.history)
        states = [s.state for s in m.log]
        ax = row[0]
        for o in objs:
            if o.kind == CONE:
                ax.plot(o.x, o.y, "^", color="#f39c12", ms=5)
            else:
                ax.add_patch(plt.Circle((o.x, o.y), o.radius, color="k", alpha=0.6))
                ax.add_patch(plt.Circle((o.x, o.y), o.radius + P.planner.r_safe, fill=False,
                                        ls="--", color="k"))
        for st, c in COL.items():
            mk = np.array([s == st for s in states])
            if mk.any():
                ax.scatter(H[mk, 1], H[mk, 2], s=4, color=c, label=st)
        ax.set_xlim(-3, max(H[:, 1].max() + 5, 25)); ax.set_ylim(-4.2, 4.2)
        ax.set_aspect("equal"); ax.set_title(title, fontsize=10); ax.legend(loc="upper right", fontsize=8)
        ax.set_xlabel("x world [m]"); ax.set_ylabel("y [m]")
        ax2 = row[1]
        t = H[:, 0]
        ax2.plot(t, H[:, 4], label="v true"); ax2.plot(t, [s.x[3] for s in m.log], "--", label="v EKF")
        ax2.plot(t, H[:, 2], label="y true"); ax2.plot(t, [s.x[1] for s in m.log], "--", label="d EKF")
        ax2.set_xlabel("t [s]"); ax2.legend(fontsize=8); ax2.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(out, dpi=110)
    print("wrote", out)


if __name__ == "__main__":
    main(*sys.argv[1:])
