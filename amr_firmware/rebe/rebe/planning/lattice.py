"""
Lattice of 5 lane-change candidates (quintic in s, varying d_f) and the Plan
object handed to the MPC.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np
_trapz = getattr(np, "trapezoid", None) or np.trapz  # NumPy 2 y 1.x, this line was added via ROS in order for both pytest to pass

from ..config import PlannerParams, VehicleParams
from ..frenet import D, DELTA, EPSI, S, ReferencePath, FrameShift, frenet_to_body
from .collision import Footprint, check_corridor, check_objects
from .quintic import QuinticProfile, min_lane_change_length, trajectory_curvature


@dataclass
class Plan:
    """Geometric reference + speed profile, sampled in s (maneuver frame)."""
    s: np.ndarray
    d: np.ndarray
    epsi_ref: np.ndarray
    kappa: np.ndarray
    delta_ff: np.ndarray
    d_f: float
    v_cruise: float
    s_stop: float | None = None      # set when stopping
    a_stop: float = 0.6
    label: str = ""
    v_table: tuple | None = None     # optional (s, v) speed profile (e.g. slow down for a turn)

    @property
    def s_start(self) -> float:
        return float(self.s[0])

    def reference(self, s_query):
        sq = np.asarray(s_query, float)
        d = np.interp(sq, self.s, self.d, left=self.d[0], right=self.d_f)
        ep = np.interp(sq, self.s, self.epsi_ref, left=self.epsi_ref[0], right=0.0)
        dff = np.interp(sq, self.s, self.delta_ff, left=self.delta_ff[0], right=0.0)
        return d, ep, dff, self.v_ref(sq)

    def v_ref(self, s_query):
        sq = np.asarray(s_query, float)
        v = np.full(sq.shape, self.v_cruise)
        if self.v_table is not None:
            v = np.minimum(v, np.interp(sq, self.v_table[0], self.v_table[1]))
        if self.s_stop is not None:
            v = np.minimum(v, np.sqrt(2.0 * self.a_stop * np.clip(self.s_stop - sq, 0.0, None)))
        return v

    def shifted(self, shift: FrameShift) -> "Plan":
        vt = None if self.v_table is None else (self.v_table[0] - shift.s0, self.v_table[1])
        return Plan(self.s - shift.s0, self.d - shift.d0, self.epsi_ref.copy(), self.kappa.copy(),
                    self.delta_ff.copy(), self.d_f - shift.d0, self.v_cruise,
                    None if self.s_stop is None else self.s_stop - shift.s0, self.a_stop, self.label, vt)

    def with_stop(self, s_stop: float, a_stop: float) -> "Plan":
        return Plan(self.s, self.d, self.epsi_ref, self.kappa, self.delta_ff, self.d_f,
                    self.v_cruise, s_stop, a_stop, self.label + "+stop", self.v_table)

    def body_frame(self, x_hat, path: ReferencePath) -> np.ndarray:
        """Samples in the current body frame (to overlay on camera/LiDAR data)."""
        return frenet_to_body(self.s, self.d, x_hat, path)


@dataclass
class Candidate:
    index: int
    offset: float
    d_f: float
    length: float
    plan: Plan
    kappa_ok: bool = True
    rate_ok: bool = True
    corridor_ok: bool = True
    collision_free: bool = True
    escort_ok: bool = True
    lane_ok: bool = True              # two_lanes + evade_left_only: False para las candidatas a la derecha
    first_collision_s: float | None = None
    min_clearance: dict = field(default_factory=dict)
    blocking_ids: list = field(default_factory=list)
    cost: float = np.inf
    cost_terms: dict = field(default_factory=dict)

    @property
    def feasible(self) -> bool:
        return (self.kappa_ok and self.rate_ok and self.corridor_ok and self.collision_free
                and self.escort_ok and self.lane_ok)

    def diagnostics(self) -> dict:
        return {"index": self.index, "d_f": self.d_f, "length": self.length,
                "feasible": self.feasible, "kappa_ok": self.kappa_ok, "rate_ok": self.rate_ok,
                "corridor_ok": self.corridor_ok, "collision_free": self.collision_free,
                "escort_ok": self.escort_ok, "lane_ok": self.lane_ok,
                "first_collision_s": self.first_collision_s, "cost": self.cost,
                "cost_terms": self.cost_terms, "min_clearance": self.min_clearance}


@dataclass
class WorldView:
    """Everything the planner needs about the surroundings, in the maneuver frame."""
    obj_s: np.ndarray
    obj_d: np.ndarray
    obj_r: np.ndarray
    obj_rsafe: np.ndarray
    obj_ids: list
    corridor_fn: callable
    inflate: float = 0.0             # k_sigma * sqrt(P_dd)
    boundary_clearance: float = 0.0  # cone radius + r_safe_cone (keeps outer candidates off the cones)
    obj_x: np.ndarray | None = None  # local Cartesian coordinates (preferred on curved paths)
    obj_y: np.ndarray | None = None
    # escort walking beside the car: max lateral shift allowed toward each side [m]
    escort_limits: dict | None = None

    def escort_ok(self, shift: float) -> bool:
        """shift = lateral displacement of the maneuver (+ = toward the left)."""
        if not self.escort_limits:
            return True
        return (shift <= self.escort_limits.get("left", np.inf) + 1e-9 and
                -shift <= self.escort_limits.get("right", np.inf) + 1e-9)

    def local(self, path: ReferencePath):
        if self.obj_x is not None:
            return self.obj_x, self.obj_y
        if len(self.obj_s) == 0:
            return self.obj_s, self.obj_d
        x, y, _ = path.to_local(self.obj_s, self.obj_d)
        return np.ravel(x), np.ravel(y)


class LatticePlanner:
    def __init__(self, planner: PlannerParams, vehicle: VehicleParams):
        self.p = planner
        self.veh = vehicle
        self.fp = Footprint(vehicle, planner.n_circles)

    # ----------------------------------------------------------- initial state
    def initial_conditions(self, x_hat, path: ReferencePath, prev: Plan | None):
        s0 = float(x_hat[S])
        if prev is not None:
            d_p = float(np.interp(s0, prev.s, prev.d, right=prev.d_f))
            if abs(d_p - x_hat[D]) < self.p.replan_eps:
                ds = 1e-3
                d_a = np.interp([s0 - ds, s0, s0 + ds], prev.s, prev.d, right=prev.d_f)
                d1 = (d_a[2] - d_a[0]) / (2 * ds)
                d2 = (d_a[2] - 2 * d_a[1] + d_a[0]) / ds**2
                return s0, d_p, d1, float(np.clip(d2, -1.0, 1.0))
        k = float(path.kappa(s0))
        ep = float(x_hat[EPSI])
        one = 1.0 - k * x_hat[D]
        d1 = np.tan(ep) * one
        kv = np.tan(x_hat[DELTA]) / self.veh.wheelbase
        d2 = (kv - k) / np.cos(ep) ** 3 if k == 0.0 else (kv - k) * one / np.cos(ep) ** 3
        return s0, float(x_hat[D]), float(d1), float(d2)

    # ----------------------------------------------------------- one candidate
    def build(self, index: int, offset: float, d_f: float, init, path: ReferencePath,
              v_plan: float) -> Candidate:
        p, veh = self.p, self.veh
        s0, d0, d1, d2 = init
        S_lc = min_lane_change_length(d_f - d0, veh.kappa_max, veh.delta_rate_max,
                                      veh.wheelbase, v_plan, p.eta, p.ds_lc_min)
        if p.epsi_lc_max > 0:
            # rumbo máximo de la quíntica = 1.875 |dd| / S: con carriles anchos (8 m) la longitud
            # mínima por curvatura daba ~11 m y >50° de rumbo, fuera del rango lineal del MPC
            S_lc = max(S_lc, 1.875 * abs(d_f - d0) / np.tan(p.epsi_lc_max))
        prof = QuinticProfile(s0, S_lc, d0, d1, d2, d_f)
        s = np.arange(s0, s0 + S_lc + p.s_hold + 1e-9, p.ds_sample)
        d, dp, dpp, _ = prof.eval(s)
        kr = np.asarray(path.kappa(s)) * np.ones_like(s)
        dkr = np.asarray(path.dkappa(s)) * np.ones_like(s)
        kap = trajectory_curvature(d, dp, dpp, kr, dkr)
        epsi_ref = np.arctan2(dp, 1.0 - kr * d)
        delta_ff = np.arctan(veh.wheelbase * kap)
        plan = Plan(s, d, epsi_ref, kap, delta_ff, d_f, p.v_cruise, label=f"cand{index}")
        c = Candidate(index, offset, d_f, S_lc, plan)
        c.kappa_ok = bool(np.max(np.abs(kap)) <= veh.kappa_max)
        dk = np.gradient(kap, s) if len(s) > 1 else np.zeros_like(s)
        c.rate_ok = bool(np.max(np.abs(dk)) * veh.wheelbase * v_plan <= veh.delta_rate_max)
        # jerk integral over the transition (sampled)
        _, _, _, d3 = prof.eval(s)
        c.cost_terms["jerk"] = float(_trapz(d3**2, s))
        c.cost_terms["kappa"] = float(np.max(np.abs(kap)))
        return c

    def evaluate(self, c: Candidate, world: WorldView, path: ReferencePath, d_pref: float) -> None:
        p = self.p
        pl = c.plan
        c.corridor_ok, _ = check_corridor(self.fp, pl.s, pl.d, pl.epsi_ref, path, world.corridor_fn)
        ox, oy = world.local(path)
        res = check_objects(self.fp, pl.s, pl.d, pl.epsi_ref, path, ox, oy,
                            world.obj_r, world.obj_rsafe, world.obj_ids, world.inflate)
        c.collision_free = res.collision_free
        c.escort_ok = world.escort_ok(c.d_f - float(pl.d[0]))
        c.first_collision_s = None if res.first_index is None else float(pl.s[res.first_index])
        c.blocking_ids = res.blocking_ids
        c.min_clearance = {i: float(v) for i, v in zip(world.obj_ids, res.min_clearance)}
        clr = sum(np.exp(-max(v, 0.0) / p.clear_lambda) for v in res.min_clearance)
        c.cost_terms["lat"] = (c.d_f - d_pref) ** 2
        c.cost_terms["clear"] = float(clr)
        c.cost = (p.w_jerk * c.cost_terms["jerk"] + p.w_lat * c.cost_terms["lat"]
                  + p.w_kappa * c.cost_terms["kappa"] + p.w_clear * c.cost_terms["clear"])
        if not c.feasible:
            c.cost = np.inf

    # ----------------------------------------------------------- lattice
    def lane_center(self, x_hat, world: WorldView, side: int) -> float:
        """Centro de un carril con dos carriles entre los conos: side=-1 derecho, +1 izquierdo."""
        s = float(x_hat[S]) + np.arange(0.0, self.p.lookahead + 1e-9, 1.0)
        lo, hi = world.corridor_fn(s)
        lo, hi = float(np.max(lo)), float(np.min(hi))    # tramo mas angosto adelante
        w = self.p.road_width if self.p.road_width > 0 else (hi - lo)
        return 0.5 * (lo + hi) + side * w / 4.0

    def terminal_offsets(self, x_hat, world: WorldView, d_pref: float) -> list[float]:
        """
        d_f values of the 5 candidates.
        mode "corridor" (default): spread across the cone corridor measured ahead,
            [lo, (lo+d_pref)/2, d_pref, (d_pref+hi)/2, hi]  with the footprint removed
        mode "offsets": d_pref + offsets * delta_d
        """
        p = self.p
        if p.lattice_mode == "offsets":
            return [d_pref + k * p.delta_d for k in p.offsets]
        s = float(x_hat[S]) + np.arange(0.0, p.lookahead + 1e-9, 1.0)
        lo, hi = world.corridor_fn(s)
        clear = self.fp.radius + world.boundary_clearance + world.inflate + p.edge_margin
        lo_eff = float(np.max(lo)) + clear
        hi_eff = float(np.min(hi)) - clear
        if hi_eff <= lo_eff:
            return [d_pref] * 5
        dp = float(np.clip(d_pref, lo_eff, hi_eff))
        if p.two_lanes:
            left = float(np.clip(self.lane_center(x_hat, world, +1), lo_eff, hi_eff))
            return [lo_eff, 0.5 * (lo_eff + dp), dp, left, hi_eff]
        return [lo_eff, 0.5 * (lo_eff + dp), dp, 0.5 * (dp + hi_eff), hi_eff]

    def plan(self, x_hat, path: ReferencePath, world: WorldView, d_pref: float,
             prev: Plan | None = None, v_plan: float | None = None) -> list[Candidate]:
        p = self.p
        v_plan = max(p.v_cruise, float(x_hat[3])) if v_plan is None else v_plan
        init = self.initial_conditions(x_hat, path, prev)
        two = p.two_lanes and p.lattice_mode == "corridor"
        if two:
            d_pref = self.lane_center(x_hat, world, -1)   # centro del carril derecho
        d_fs = self.terminal_offsets(x_hat, world, d_pref)
        if two:
            d_pref = d_fs[2]      # el mismo valor ya recortado al corredor -> offset 0 = carril derecho
        out = []
        for i, d_f in enumerate(d_fs):
            off = d_f - d_pref
            c = self.build(i, off, d_f, init, path, v_plan)
            if two and p.evade_left_only and i < 2:
                c.lane_ok = False     # no esquivar dentro del carril derecho: rebase = cambio al izquierdo
            self.evaluate(c, world, path, d_pref)
            out.append(c)
        return out

    def recheck(self, plan: Plan, s_from: float, world: WorldView, path: ReferencePath):
        """
        Collision/corridor check of an existing plan from s_from on. Beyond its last
        sample the plan continues straight at d_f (as Plan.reference does), so the check
        always covers at least ``lookahead`` metres ahead of the vehicle.
        """
        m = plan.s >= s_from - 1e-9
        s, d, e = plan.s[m], plan.d[m], plan.epsi_ref[m]
        s_end = s_from + self.p.lookahead
        last = s[-1] if s.size else s_from
        if last < s_end:
            ext = np.arange(last + self.p.ds_sample if s.size else s_from, s_end + 1e-9, self.p.ds_sample)
            s = np.concatenate([s, ext])
            d = np.concatenate([d, np.full(ext.shape, plan.d_f)])
            e = np.concatenate([e, np.zeros(ext.shape)])
        cor_ok, _ = check_corridor(self.fp, s, d, e, path, world.corridor_fn)
        ox, oy = world.local(path)
        res = check_objects(self.fp, s, d, e, path, ox, oy, world.obj_r,
                            world.obj_rsafe, world.obj_ids, world.inflate)
        first = None if res.first_index is None else float(s[res.first_index])
        esc_ok = world.escort_ok(plan.d_f - float(d[0])) if d.size else True
        blockers = list(res.blocking_ids) + ([] if esc_ok else ["escort"])
        return cor_ok and res.collision_free and esc_ok, first, blockers