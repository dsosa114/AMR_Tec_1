"""
Closed-loop demo of the 90 degree turn routine at cone corners:
left L-corner, right L-corner, T-junction (must stop), obstacle inside the turn.

    python examples/run_turn_scenarios.py turn_scenarios.png
"""
import sys
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from rebe.config import load_default_params                              # noqa: E402
from rebe.perception import CONE                                         # noqa: E402
from rebe.sim import WorldObject, l_corner, run, t_junction              # noqa: E402
from rebe.perception import OBSTACLE                                     # noqa: E402

COL = {"CRUISE": "#2a6fdb", "EVADE": "#e08a00", "STOP": "#c0392b", "WAIT": "#7f8c8d", "TURN": "#16a085"}


def main(out="turn_scenarios.png"):
    P = load_default_params()
    obs = WorldObject(26.0, 3.0, 0.4, OBSTACLE, t_on=24.0, t_off=40.0)
    scen = [("L-corner, left (exit 6 m)", l_corner(1), 50.0),
            ("L-corner, right (exit 6 m)", l_corner(-1), 50.0),
            ("T-junction: ambiguous -> stop and wait", t_junction(), 40.0),
            ("Obstacle in the turn (t=24-40 s): stop, wait, resume", l_corner(1) + [obs], 65.0)]
    fig, axes = plt.subplots(1, 4, figsize=(20, 6.5))
    for ax, (title, objs, T) in zip(axes, scen):
        m, sim = run(P, objs, T)
        H = np.array(sim.history)
        states = [s.state for s in m.log]
        for o in objs:
            if o.kind == CONE:
                ax.plot(o.x, o.y, "^", color="#f39c12", ms=4)
            else:
                ax.add_patch(plt.Circle((o.x, o.y), o.radius, color="k", alpha=0.6))
                ax.add_patch(plt.Circle((o.x, o.y), o.radius + P.planner.r_safe, fill=False, ls="--", color="k"))
        for st, c in COL.items():
            k = np.array([s == st for s in states])
            if k.any():
                ax.scatter(H[k, 1], H[k, 2], s=4, color=c, label=st)
        # vehicle outline every 2 s
        for i in range(0, len(H), 20):
            t, X, Y, psi = H[i, :4]
            V = P.vehicle
            corners = np.array([[-V.l_rear, -V.width / 2], [V.l_front, -V.width / 2],
                                [V.l_front, V.width / 2], [-V.l_rear, V.width / 2], [-V.l_rear, -V.width / 2]])
            R = np.array([[np.cos(psi), -np.sin(psi)], [np.sin(psi), np.cos(psi)]])
            w = corners @ R.T + [X, Y]
            ax.plot(w[:, 0], w[:, 1], color="0.6", lw=0.6)
        ts = [e for e in m.events if e[1] == "turn_start"]
        if ts:
            ax.text(0.02, 0.02, f"R = {ts[0][3]} m, exit width est. {ts[0][5]} m",
                    transform=ax.transAxes, fontsize=9)
        ax.set_aspect("equal"); ax.set_xlim(0, 36); ax.set_ylim(-20, 20)
        ax.set_title(title, fontsize=10); ax.legend(loc="upper left", fontsize=8)
        ax.set_xlabel("x world [m]")
    axes[0].set_ylabel("y world [m]")
    fig.tight_layout(); fig.savefig(out, dpi=110); print("wrote", out)


if __name__ == "__main__":
    main(*sys.argv[1:])
