"""
90 degree turn routine at an L-shaped cone corner.

Scene (left turn shown; a right turn is the mirror image). Frame: x along the entry
corridor, y to the left. The car sees a WALL of cones ahead:

          exit inner line |   EXIT   | wall / exit outer line
                          o          o
                          o          o
    left line o  o  o  o  o (corner) o
                                     o   <- wall of cones across the corridor
    ===> car                         o
    right line o  o  o  o  o  o  o  o o

1. CornerDetector: finds the wall (>= 3 cones at about the same x, at least one of
   them inside the corridor), fits the two side lines, and decides which side is
   OPEN: its line ends well before the wall (and/or cones of the exit's inner line
   are seen beyond it), while the other line reaches the wall. Exactly one open
   side -> turn direction. Both open (T-junction) or none (dead end) -> no turn:
   the normal safety logic stops the car before the wall.
2. TurnDesigner: in a new frame with s = 0 at the start of the routine (the car's
   current position), builds straight -> clothoid -> arc -> clothoid -> straight
   paths (TurnPath) whose exit line is the exit corridor centerline, for
   ``n_radii`` radii between R_min/margin and +span. Clothoid length from the
   steering-rate limit at v_turn. Each candidate is checked with the vehicle
   footprint against every cone/obstacle (r_safe_cone / r_safe); the feasible
   candidate with the largest clearance wins (ties -> larger radius).
3. TurnRoutine: holds the chosen path, gives the Plan (speed: slow down to v_turn
   before the first clothoid, speed back up after the second), the MPC corridor,
   allows re-design while the car is still on the straight approach, and says
   when the routine is over (then the master starts a straight frame on the exit
   corridor centerline, s = 0 again).
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import numpy as np

from ..config import TurnParams, VehicleParams
from ..frenet import TurnPath
from .collision import Footprint
from .lattice import Plan

NAN = float("nan")


# ============================================================== corner detection
@dataclass
class CornerContext:
    """What the detector needs, in the current maneuver frame (x along the entry corridor)."""
    cones: np.ndarray            # (N, 2) local x, y of confirmed cones
    cone_ids: list
    vehicle_pose: tuple          # (x, y, psi) rear axle, local frame
    y_center: float              # entry corridor centerline (prior)
    width: float                 # entry corridor width (prior)
    fov_range: float = 15.0
    fov_half_angle: float = 0.96


@dataclass
class CornerEstimate:
    status: str                  # none | wall | ambiguous | dead_end | narrow | ok
    direction: int = 0           # +1 left, -1 right
    s_wall: float = NAN
    s_corner: float = NAN        # x of the exit's inner line (inner corner)
    exit_width: float = NAN
    x_exit: float = NAN          # exit corridor centerline (x = const)
    y_center: float = NAN        # entry centerline at the corner
    gaps: dict = field(default_factory=dict)
    wall_ids: list = field(default_factory=list)
    info: dict = field(default_factory=dict)


def _line_fit(x, y):
    if len(x) == 1:
        return float(y[0]), 0.0
    A = np.column_stack([np.ones_like(x), x])
    c, *_ = np.linalg.lstsq(A, y, rcond=None)
    return float(c[0]), float(c[1])


class CornerDetector:
    def __init__(self, params: TurnParams):
        self.p = params

    def _in_fov(self, ctx: CornerContext, x, y) -> bool:
        xv, yv, pv = ctx.vehicle_pose
        dx, dy = x - xv, y - yv
        bx = math.cos(pv) * dx + math.sin(pv) * dy
        by = -math.sin(pv) * dx + math.cos(pv) * dy
        return bx > 0.5 and math.hypot(bx, by) < ctx.fov_range - 0.5 and \
            abs(math.atan2(by, bx)) < ctx.fov_half_angle - 0.05

    def detect(self, ctx: CornerContext) -> CornerEstimate:
        p = self.p
        xv = ctx.vehicle_pose[0]
        if len(ctx.cones) == 0:
            return CornerEstimate("none")
        X, Y = ctx.cones[:, 0], ctx.cones[:, 1]
        ids = np.asarray(ctx.cone_ids)
        sel = (X > xv - 2.0) & (X < xv + p.detect_range)
        X, Y, ids = X[sel], Y[sel], ids[sel]
        if X.size < p.wall_min_cones:
            return CornerEstimate("none")
        yc, hw = ctx.y_center, 0.5 * ctx.width
        inside = np.abs(Y - yc) < hw - max(p.line_inlier, 1.0)

        # ---- wall: nearest group of cones at ~ the same x, crossing the corridor
        order = np.argsort(X)
        groups, cur = [], [order[0]]
        for a, b in zip(order[:-1], order[1:]):
            if X[b] - X[a] < p.wall_s_tol:
                cur.append(b)
            else:
                groups.append(cur); cur = [b]
        groups.append(cur)
        wall = None
        for g in groups:
            g = np.array(g)
            # a wall crosses the corridor: cones inside it and on BOTH sides of the centerline
            # (the exit's inner line is also at ~constant x, but only on one side)
            if (len(g) >= p.wall_min_cones and np.median(X[g]) > xv + 1.0 and inside[g].any()
                    and Y[g].min() < yc < Y[g].max() and np.ptp(Y[g]) >= p.wall_min_span):
                wall = g
                break
        if wall is None:
            return CornerEstimate("none")
        s_wall = float(np.median(X[wall]))
        rest = np.setdiff1d(np.arange(X.size), wall)

        out = CornerEstimate("wall", s_wall=s_wall, wall_ids=[ids[i] for i in wall])
        side_info = {}
        for side, sgn in (("left", 1), ("right", -1)):
            prior = yc + sgn * hw
            cand = rest[np.abs(Y[rest] - prior) < 1.0]
            if cand.size >= 2:
                c0, c1 = _line_fit(X[cand], Y[cand])
                inl = cand[np.abs(Y[cand] - (c0 + c1 * X[cand])) < p.line_inlier]
                if inl.size >= 2:
                    c0, c1 = _line_fit(X[inl], Y[inl])
            else:
                c0, c1, inl = prior, 0.0, cand
            line = lambda x, c0=c0, c1=c1: c0 + c1 * x
            xs = np.sort(X[inl]) if inl.size else np.zeros(0)
            sp = float(np.median(np.diff(xs))) if xs.size >= 3 else 3.0
            before = xs[xs < s_wall - 0.5]
            last = float(before.max()) if before.size else NAN
            continues = bool((xs > s_wall + 1.0).any())
            # cones of the exit's inner line: beyond this side's line, near the wall region
            beyond = rest[sgn * (Y[rest] - line(X[rest])) > p.exit_line_offset]
            beyond = beyond[(X[beyond] < s_wall - 0.5) & (X[beyond] > (last if np.isfinite(last) else xv) - 1.0)]
            exit_x = float(np.median(X[beyond])) if beyond.size >= 2 and np.std(X[beyond]) < 0.6 else NAN
            gap = s_wall - last if np.isfinite(last) else NAN
            # did we look where the next cone would be if the line continued?
            observed = np.isfinite(last) and self._in_fov(ctx, last + sp, line(last + sp))
            open_ = (not continues and np.isfinite(gap) and gap >= p.exit_width_min and
                     ((observed and gap > p.gap_factor * sp) or np.isfinite(exit_x)))
            closed = (not continues and np.isfinite(gap) and gap <= p.gap_factor * sp
                      and not np.isfinite(exit_x))
            side_info[side] = dict(line=(c0, c1), last=last, gap=gap, spacing=sp, continues=continues,
                                   observed=bool(observed), exit_x=exit_x, open=bool(open_),
                                   closed=bool(closed))
        out.gaps = {k: v["gap"] for k, v in side_info.items()}
        out.info = side_info
        L, R = side_info["left"], side_info["right"]
        if L["continues"] or R["continues"]:
            return CornerEstimate("none", info=side_info)     # corridor goes on: not a corner
        if L["open"] and R["open"]:
            out.status = "ambiguous"
            return out
        if L["closed"] and R["closed"]:
            out.status = "dead_end"
            return out
        if not ((L["open"] and R["closed"]) or (R["open"] and L["closed"])):
            return out                                        # "wall": not resolved yet
        inner = L if L["open"] else R
        out.direction = 1 if L["open"] else -1
        out.s_corner = inner["exit_x"] if np.isfinite(inner["exit_x"]) else inner["last"]
        out.exit_width = s_wall - out.s_corner
        out.x_exit = 0.5 * (out.s_corner + s_wall)
        cl, cr = L["line"], R["line"]
        out.y_center = 0.5 * ((cl[0] + cl[1] * out.x_exit) + (cr[0] + cr[1] * out.x_exit))
        out.status = "ok" if out.exit_width >= p.exit_width_min else "narrow"
        return out


# ============================================================== turn design
@dataclass
class TurnCandidate:
    index: int
    radius: float
    clothoid_length: float
    l_in: float
    path: TurnPath | None
    feasible: bool
    min_clearance: float
    score: float
    reason: str = ""

    def diagnostics(self) -> dict:
        return {k: getattr(self, k) for k in ("index", "radius", "clothoid_length", "l_in",
                                               "feasible", "min_clearance", "score", "reason")}


class TurnDesigner:
    def __init__(self, params: TurnParams, vehicle: VehicleParams, eta: float = 0.7,
                 n_circles: int = 3):
        self.p = params
        self.veh = vehicle
        self.eta = eta
        self.fp = Footprint(vehicle, n_circles)

    def radii(self, direction: int) -> np.ndarray:
        d_lim = self.veh.delta_max if direction > 0 else abs(self.veh.delta_min)
        r_lo = self.veh.wheelbase / math.tan(d_lim) / self.p.radius_margin
        return np.linspace(r_lo, r_lo + self.p.radius_span, self.p.n_radii)

    def design(self, corner: CornerEstimate, origin: tuple, objects: tuple, v_now: float,
               inflate: float = 0.0) -> tuple[list[TurnCandidate], TurnCandidate | None]:
        """
        origin: (xo, yo, psio) of the routine frame (s = 0) in the current local frame.
        objects: (x, y, r, r_safe) arrays in the CURRENT local frame.
        """
        p, veh = self.p, self.veh
        xo, yo, po = origin
        c, s = math.cos(po), math.sin(po)
        x_ip = c * (corner.x_exit - xo)            # IP on the entry line through the car
        ox, oy, orad, osafe = objects
        if len(ox):
            dx, dy = np.asarray(ox) - xo, np.asarray(oy) - yo
            ox_n, oy_n = c * dx + s * dy, -s * dx + c * dy
        else:
            ox_n = oy_n = np.zeros(0)
        v_t = p.v_turn
        l_in_min = 0.3 + v_now * veh.actuation_delay
        if v_now > v_t:
            l_in_min += (v_now**2 - v_t**2) / (2.0 * p.a_approach)
        cands = []
        for i, R in enumerate(self.radii(corner.direction)):
            Lc = max(p.clothoid_min, v_t * math.atan(veh.wheelbase / R) / (self.eta * veh.delta_rate_max))
            Lc = min(Lc, 0.9 * R * p.angle)
            T = TurnPath.tangent_length(R, Lc, p.angle)
            l_in = x_ip - T
            if l_in < l_in_min:
                cands.append(TurnCandidate(i, R, Lc, l_in, None, False, NAN, -np.inf, "too close"))
                continue
            path = TurnPath(R, Lc, corner.direction, p.angle, l_in, p.l_out)
            sq = np.arange(0.0, path.s_turn_end + p.exit_settle + 1e-9, 0.25)
            cen = self.fp.centers(sq, np.zeros_like(sq), np.zeros_like(sq), path)   # (K, n, 2)
            if len(ox_n):
                o = np.column_stack([ox_n, oy_n])
                dist = np.linalg.norm(cen[:, :, None, :] - o[None, None, :, :], axis=-1).min(axis=(0, 1))
                clear = dist - (self.fp.radius + np.asarray(orad) + np.asarray(osafe) + inflate)
                mc = float(clear.min())
            else:
                mc = np.inf
            feas = mc >= 0.0
            score = min(mc, 1.5) + 0.05 * R if feas else -np.inf
            cands.append(TurnCandidate(i, R, Lc, l_in, path, feas, mc, score,
                                       "" if feas else "collision"))
        ok = [c_ for c_ in cands if c_.feasible]
        best = max(ok, key=lambda c_: c_.score) if ok else None
        return cands, best


# ============================================================== routine
class TurnRoutine:
    """An executing 90 degree turn (all quantities in the routine frame, s = 0 at its start)."""

    def __init__(self, corner: CornerEstimate, cand: TurnCandidate, params: TurnParams,
                 vehicle: VehicleParams, v_cruise: float, entry_y_center: float, entry_width: float):
        self.p, self.veh = params, vehicle
        self.corner = corner
        self.direction = corner.direction
        self.v_cruise = v_cruise
        self.entry_y_center = entry_y_center      # entry centerline in the routine frame
        self.entry_width = entry_width
        self.exit_width = corner.exit_width
        self.set_candidate(cand)

    def set_candidate(self, cand: TurnCandidate) -> None:
        self.cand = cand
        self.path: TurnPath = cand.path
        self.s_ts = self.path.s_turn_start
        self.s_te = self.path.s_turn_end

    def plan(self) -> Plan:
        p = self.p
        s = np.arange(0.0, self.path.length + 1e-9, 0.25)
        k = np.asarray(self.path.kappa(s))
        a = p.a_approach
        # approach: brake down to v_turn at the first clothoid; v_turn through the turn;
        # speed back up after the second clothoid
        v_app = np.sqrt(p.v_turn**2 + 2 * a * np.clip(self.s_ts - s, 0, None))
        v_exit = np.sqrt(p.v_turn**2 + 2 * a * np.clip(s - self.s_te, 0, None))
        v = np.minimum(self.v_cruise, np.where(s <= self.s_te, v_app, v_exit))
        return Plan(s, np.zeros_like(s), np.zeros_like(s), k, np.arctan(self.veh.wheelbase * k), 0.0,
                    self.v_cruise, label=f"turn{'L' if self.direction > 0 else 'R'}_R{self.cand.radius:.1f}",
                    v_table=(s, v))

    def corridor(self, s):
        s = np.asarray(s, float)
        h = self.p.corridor_half
        return np.full(s.shape, -h), np.full(s.shape, h)

    def refining(self, s_now: float) -> bool:
        return s_now < self.s_ts - self.p.refine_margin

    def done(self, s_now: float) -> bool:
        return s_now >= self.s_te + self.p.exit_settle
