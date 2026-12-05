"""
Behavior / safety state machine.

    CRUISE : follow the preferred lane (d_f = d_pref)
    EVADE  : lane change around a static obstacle (d_f != d_pref)
    STOP   : the active path is blocked and NO feasible collision-free
             candidate exists (obstacle too close to evade) -> brake to a stop
             before it (emergency braking if the comfortable stop no longer fits)
    WAIT   : stopped; hold the brake until the blocking obstacle has been gone
             for t_clear seconds, then resume CRUISE
    TURN   : 90 degree turn at an L-shaped cone corner (see planning/turn.py).
             Entered from any other state once the corner is confirmed and a
             collision-free clothoid path exists. A blocked turn path -> STOP/WAIT
             and then the turn resumes. When the turn is over -> CRUISE on the
             exit corridor.

Every change of the selected maneuver sets ``new_maneuver`` so the Master
Controller resets the maneuver frame (s = 0) and shifts the map and the plan.
Turn start/end also change the reference path: ``reset = (s0, d0, new_path)``.
"""
from __future__ import annotations

import enum
from dataclasses import dataclass, field

import numpy as np

from collections import deque

from ..config import PlannerParams, TurnParams, VehicleParams
from ..frenet import D, S, V, ReferencePath, StraightPath, vehicle_local_pose
from .lattice import Candidate, LatticePlanner, Plan, WorldView
from .turn import CornerContext, CornerDetector, TurnDesigner, TurnRoutine


class State(enum.Enum):
    CRUISE = "CRUISE"
    EVADE = "EVADE"
    STOP = "STOP"
    WAIT = "WAIT"
    TURN = "TURN"


@dataclass
class BehaviorOutput:
    state: State
    plan: Plan | None
    new_maneuver: bool = False
    hold_brake: bool = False
    emergency: bool = False
    candidates: list = field(default_factory=list)
    info: dict = field(default_factory=dict)
    reset: tuple | None = None            # (s0, d0, new_path): frame reset with a new reference path
    path_update: ReferencePath | None = None   # same frame, refined path (turn re-design)
    lane_reset_width: float | None = None # corridor width to restart the lane model with
    corridor_fn: object | None = None     # corridor override (turn)


class BehaviorFSM:
    def __init__(self, planner: PlannerParams, vehicle: VehicleParams,
                 lattice: LatticePlanner | None = None, turn: TurnParams | None = None):
        self.p = planner
        self.veh = vehicle
        self.lattice = lattice or LatticePlanner(planner, vehicle)
        self.tp = turn or TurnParams()
        self.detector = CornerDetector(self.tp)
        self.designer = TurnDesigner(self.tp, vehicle, planner.eta, planner.n_circles)
        self.turn: TurnRoutine | None = None
        self._corner_hist: deque = deque(maxlen=self.tp.confirm_ticks)
        self.last_corner = None
        self.last_turn_candidates: list = []
        self.wall_clearance = 0.15 + planner.r_safe_cone     # cone radius + r_safe_cone
        self.state = State.CRUISE
        self.plan: Plan | None = None
        self.slot: int | None = None
        self._clear_since: float | None = None
        self.extend_margin = 6.0      # rebuild the plan when less than this remains [m]

    # ---------------------------------------------------------------- helpers
    def _cost_of(self, cands: list[Candidate], slot: int | None) -> float:
        for c in cands:
            if c.index == slot:
                return c.cost
        return np.inf

    def _stop_plan(self, base: Plan, s_block: float | None, s_now: float) -> Plan:
        s_stop = (s_block if s_block is not None else s_now) - self.p.m_stop
        return base.with_stop(max(s_stop, s_now), self.p.a_stop)

    def _emergency(self, plan: Plan, x_hat) -> bool:
        if plan.s_stop is None:
            return False
        v = float(x_hat[V])
        need = v * self.veh.actuation_delay + v * v / (2.0 * abs(self.veh.a_comfort))
        return (plan.s_stop - float(x_hat[S])) < need and v > self.p.v_stopped

    # ---------------------------------------------------------------- turn
    def _approach_wall(self, t, x_hat, path, world: WorldView, est, info) -> BehaviorOutput:
        """
        A wall of cones is ahead. While the corner is being confirmed ('wall'/'ok') keep
        going straight with a stop point before the wall (the wall cones are not treated
        as obstacles to evade). If the corner is ambiguous (T-junction), a dead end or too
        narrow: STOP before the wall (and WAIT). Other obstacles are still checked.
        """
        s_now = float(x_hat[S])
        s_stop = est.s_wall - (self.veh.l_front + self.wall_clearance + self.p.m_stop)
        base = self.plan if self.plan is not None else self.straight_plan(s_now)
        keep = [i for i, oid in enumerate(world.obj_ids) if oid not in set(est.wall_ids)]
        ox, oy = world.local(path)
        sub = WorldView(world.obj_s[keep], world.obj_d[keep], world.obj_r[keep], world.obj_rsafe[keep],
                        [world.obj_ids[i] for i in keep], world.corridor_fn, world.inflate,
                        world.boundary_clearance, ox[keep], oy[keep], world.escort_limits)
        ok, s_block, blockers = self.lattice.recheck(base, s_now, sub, path)
        if not ok and s_block is not None:
            s_stop = min(s_stop, s_block - self.p.m_stop)
        self.plan = base.with_stop(max(s_stop, s_now), self.p.a_stop)
        if est.status in ("ambiguous", "dead_end", "narrow") or not ok:
            if self.state not in (State.STOP, State.WAIT):
                self.state = State.STOP
                self._clear_since = None
            if self.state == State.STOP and float(x_hat[V]) < self.p.v_stopped:
                self.state = State.WAIT
        info["approach"] = f"wall at s={est.s_wall:.1f} ({est.status}), stop at {s_stop:.1f}"
        return BehaviorOutput(self.state, self.plan, hold_brake=self.state == State.WAIT,
                              emergency=self.state == State.STOP and self._emergency(self.plan, x_hat),
                              info=info)

    def _try_start_turn(self, x_hat, path, world: WorldView, ctx: CornerContext, info):
        est = self.detector.detect(ctx)
        self.last_corner = est
        info["corner"] = est.status
        if est.status == "ok":
            self._corner_hist.append(est.direction)
        else:
            self._corner_hist.clear()
        if len(self._corner_hist) < self._corner_hist.maxlen or len(set(self._corner_hist)) != 1:
            return None
        s0, d0 = float(x_hat[S]), float(x_hat[D])
        xo, yo, po = path.to_local(s0, d0)
        rsafe = world.obj_rsafe
        ox, oy = world.local(path)
        cands, best = self.designer.design(est, (float(xo), float(yo), float(po)),
                                           (ox, oy, world.obj_r, rsafe), float(x_hat[V]), world.inflate)
        self.last_turn_candidates = cands
        info["turn_candidates"] = [c.diagnostics() for c in cands]
        if best is None:
            info["turn"] = "no feasible turn path"
            return None
        self.turn = TurnRoutine(est, best, self.tp, self.veh, self.p.v_cruise,
                                entry_y_center=ctx.y_center - d0, entry_width=ctx.width)
        self.plan = self.turn.plan()
        self.slot = None
        self.state = State.TURN
        self._corner_hist.clear()
        info["turn"] = f"start dir={est.direction:+d} R={best.radius:.2f} l_in={best.l_in:.2f}"
        return BehaviorOutput(self.state, self.plan, new_maneuver=True, info=info,
                              reset=(s0, d0, best.path), corridor_fn=self.turn.corridor)

    def _step_turn(self, t, x_hat, path, world: WorldView, ctx, info) -> BehaviorOutput:
        r = self.turn
        s_now = float(x_hat[S])
        out_kw = {"corridor_fn": r.corridor}
        if self.state in (State.STOP, State.WAIT):
            return self._step_stopped(t, x_hat, path, world, 0.0, [], info, extra=out_kw)
        # refine the design while still on the straight approach
        if ctx is not None and r.refining(s_now):
            est = self.detector.detect(ctx)
            if est.status == "ok" and est.direction == r.direction:
                cands, best = self.designer.design(est, (0.0, 0.0, 0.0),
                                                   (*world.local(path), world.obj_r, world.obj_rsafe),
                                                   float(x_hat[V]), world.inflate)
                self.last_turn_candidates = cands
                if best is not None:
                    r.corner = est
                    r.exit_width = est.exit_width
                    r.set_candidate(best)
                    self.plan = r.plan()
                    out_kw["path_update"] = r.path
                    info["turn"] = f"refined R={best.radius:.2f} l_in={best.l_in:.2f}"
        if r.done(s_now):
            # routine over: straight frame on the exit corridor centerline, s = 0 again
            self.turn = None
            self.state = State.CRUISE
            straight = StraightPath()
            self.plan = self.straight_plan(0.0)
            self.slot = len(self.p.offsets) // 2
            info["turn"] = "done"
            return BehaviorOutput(self.state, self.plan, new_maneuver=True, info=info,
                                  reset=(s_now, 0.0, straight), lane_reset_width=r.exit_width)
        ok, s_block, blockers = self.lattice.recheck(self.plan, s_now, world, path)
        info["blockers"] = blockers
        if not ok:
            self.plan = self._stop_plan(self.plan, s_block, s_now)
            self.state = State.STOP
            self._clear_since = None
            return BehaviorOutput(self.state, self.plan, emergency=self._emergency(self.plan, x_hat),
                                  info=info, **out_kw)
        return BehaviorOutput(self.state, self.plan, info=info, **out_kw)

    def straight_plan(self, s0: float, length: float = 20.0) -> Plan:
        s = np.arange(s0, s0 + length + 1e-9, self.p.ds_sample)
        z = np.zeros_like(s)
        return Plan(s, z, z.copy(), z.copy(), z.copy(), 0.0, self.p.v_cruise, label="straight")

    # ---------------------------------------------------------------- main
    def step(self, t: float, x_hat, path: ReferencePath, world: WorldView,
             d_pref: float, corner_ctx: CornerContext | None = None) -> BehaviorOutput:
        s_now = float(x_hat[S])
        if self.turn is not None:
            return self._step_turn(t, x_hat, path, world, corner_ctx, {})
        info0 = {}
        if corner_ctx is not None:
            out = self._try_start_turn(x_hat, path, world, corner_ctx, info0)
            if out is not None:
                return out
            est = self.last_corner
            if est is not None and est.status != "none":
                return self._approach_wall(t, x_hat, path, world, est, info0)
        cands = self.lattice.plan(x_hat, path, world, d_pref, prev=self.plan)
        feasible = [c for c in cands if c.feasible]
        best = min(feasible, key=lambda c: c.cost) if feasible else None
        info = {"n_feasible": len(feasible), "best": None if best is None else best.index, **info0}

        if self.state in (State.STOP, State.WAIT):
            return self._step_stopped(t, x_hat, path, world, d_pref, cands, info)

        # ----- driving states (CRUISE / EVADE)
        active_ok, s_block, blockers = (False, None, [])
        if self.plan is not None:
            active_ok, s_block, blockers = self.lattice.recheck(self.plan, s_now, world, path)
        info["blockers"] = blockers

        if active_ok:
            # candidates are identified by lattice SLOT: d_f values move slightly with the
            # corridor estimate and must not restart the maneuver every tick
            switch = (best is not None and best.index != self.slot
                      and best.cost < (1.0 - self.p.hysteresis) * self._cost_of(cands, self.slot))
            if switch and self._return_blocked(best, s_now, world):
                switch = False
                info["return_blocked"] = True
            if switch:
                return self._start(best, cands, info)
            if self.plan.s[-1] - s_now < self.extend_margin:     # extend, same maneuver
                same = [c for c in feasible if c.index == self.slot]
                if same:
                    self.plan = same[0].plan
            return BehaviorOutput(self.state, self.plan, candidates=cands, info=info)

        if best is not None:                                      # blocked (or no plan): evade
            return self._start(best, cands, info)

        # blocked and nothing feasible: STOP
        base = self.plan if self.plan is not None else cands[len(cands) // 2].plan
        if s_block is None:
            s_block = next((c.first_collision_s for c in cands
                            if abs(c.d_f - base.d_f) < 1e-6), None)
        self.plan = self._stop_plan(base, s_block, s_now)
        self.state = State.STOP
        self._clear_since = None
        return BehaviorOutput(self.state, self.plan, emergency=self._emergency(self.plan, x_hat),
                              candidates=cands, info=info)

    def _return_blocked(self, best: Candidate, s_now: float, world: WorldView) -> bool:
        """
        Dos carriles: después de cambiarse al carril izquierdo, no regresar al derecho mientras
        haya un objeto en el carril derecho que el auto todavía no rebasa por completo (su
        parte trasera + return_margin). Sin esto el auto regresaba en cuanto la trayectoria de
        regreso apenas libraba el obstáculo: esquivaba a medias en lugar de cambiarse de carril.
        """
        if not getattr(self.p, "two_lanes", False) or self.state != State.EVADE or abs(best.offset) > 1e-6:
            return False
        w = self.p.road_width if self.p.road_width > 0 else 2 * self.p.lane_width
        band = 0.25 * w                                   # medio carril
        s_rear = s_now - self.veh.l_rear - self.p.return_margin
        for s_o, d_o, r_o in zip(world.obj_s, world.obj_d, world.obj_r):
            if abs(d_o - best.d_f) < band - r_o and s_o + r_o > s_rear:
                return True
        return False

    def _start(self, c: Candidate, cands, info) -> BehaviorOutput:
        self.plan = c.plan
        self.slot = c.index
        # offsets are relative to d_pref, so offset 0 <=> back in the preferred lane
        self.state = State.CRUISE if abs(c.offset) < 1e-6 else State.EVADE
        return BehaviorOutput(self.state, self.plan, new_maneuver=True, candidates=cands, info=info)

    def _step_stopped(self, t, x_hat, path, world, d_pref, cands, info, extra=None) -> BehaviorOutput:
        extra = extra or {}
        s_now = float(x_hat[S])
        # is the stopping path clear again (obstacle gone)?
        ok, s_block, blockers = self.lattice.recheck(self.plan, s_now, world, path)
        info["blockers"] = blockers
        if ok:
            if self._clear_since is None:
                self._clear_since = t
        else:
            self._clear_since = None
            # keep the stop point in front of the (possibly re-estimated) obstacle
            if s_block is not None:
                self.plan = self._stop_plan(self.plan, s_block, s_now)

        if self._clear_since is not None and t - self._clear_since >= self.p.t_clear and self.turn is not None:
            # resume the turn routine (same frame, same path)
            self._clear_since = None
            self.state = State.TURN
            self.plan = self.turn.plan()
            return BehaviorOutput(self.state, self.plan, info=info, **extra)
        if self._clear_since is not None and t - self._clear_since >= self.p.t_clear:
            # resume: new straight maneuver in the current lane
            same = [c for c in cands if c.feasible and c.index == self.slot]
            pick = same[0] if same else next((c for c in cands if c.feasible), None)
            if pick is not None:
                self._clear_since = None
                out = self._start(pick, cands, info)
                return out

        if self.state == State.STOP and float(x_hat[V]) < self.p.v_stopped:
            self.state = State.WAIT
        hold = self.state == State.WAIT
        return BehaviorOutput(self.state, self.plan, hold_brake=hold,
                              emergency=(self.state == State.STOP and self._emergency(self.plan, x_hat)),
                              candidates=cands, info=info, **extra)

    def apply_shift(self, shift) -> None:
        if self.plan is not None:
            self.plan = self.plan.shifted(shift)