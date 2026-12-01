"""
Module 5 — Linear MPC, linearized at the last Kalman estimate.

Per solve:
  1. x_bar = EKF estimate forward-predicted by the actuation delay (done by the caller)
  2. linearize the Frenet model at (x_bar with v >= v_lin_min, u_prev, kappa(s_bar))
  3. exact ZOH discretization -> LTI model over the horizon, kappa_k as known disturbance
  4. sparse QP (OSQP):
        states  x_k = [d, e_psi, v, delta]   k = 1..N
        inputs  u_k = [delta_cmd, a]          k = 0..N-1
        slacks  eps_k >= 0 on the corridor    k = 1..N
                w_k   >= 0 on v_k >= 0          k = 1..N  (with the jerk limit, a hard v >= 0
                                                   is infeasible when braking to a stop)
"""
from __future__ import annotations

import time
from dataclasses import dataclass, field

import numpy as np
import osqp
import scipy.sparse as sp
from scipy.linalg import solve_discrete_are

from ..config import MPCParams, VehicleParams
from ..frenet import BW, D, DELTA, EPSI, S, V, FrenetKinematicModel, ReferencePath, discretize_zoh

M_IDX = [D, EPSI, V, DELTA]      # MPC state = subset of the EKF state
NXM, NUM = 4, 2
ID, IE, IV, IDL = range(4)       # indices inside the MPC state


@dataclass
class MPCResult:
    u0: np.ndarray
    x_pred: np.ndarray           # (N+1, 4) including x0
    u_pred: np.ndarray           # (N, 2)
    s_pred: np.ndarray           # (N+1,)
    status: str
    solve_time: float
    fallback: int = 0            # 0 = fresh solution, k = k-th reused solution, -1 = stop command
    refs: dict = field(default_factory=dict)


class MPCController:
    def __init__(self, mpc: MPCParams, vehicle: VehicleParams):
        self.p = mpc
        self.veh = vehicle
        self.model = FrenetKinematicModel(vehicle)
        self._P_cache: dict = {}
        self._last: MPCResult | None = None
        self._fallback_count = 0

    # ------------------------------------------------------------ linear model
    def linear_model(self, x_bar: np.ndarray, u_prev: np.ndarray, path: ReferencePath):
        xl = x_bar.copy()
        xl[V] = max(xl[V], self.p.v_lin_min)
        kap = float(path.kappa(xl[S]))
        lin = self.model.jacobians(xl, u_prev, kap, float(path.dkappa(xl[S])))
        A = lin.A[np.ix_(M_IDX, M_IDX)]
        B = lin.B[M_IDX, :]
        E = lin.E[M_IDX]
        # s and b_w are not MPC states: fold their (frozen) contribution into the affine term
        c = lin.c[M_IDX] + lin.A[M_IDX, S] * xl[S] + lin.A[M_IDX, BW] * xl[BW]
        return discretize_zoh(A, B, E, c, self.p.dt) + (kap,)

    def _terminal_P(self, Ad, Bd, v_lin, kap):
        key = (round(v_lin, 1), round(kap, 3))
        if key not in self._P_cache:
            p = self.p
            Q = np.diag([p.q_d, p.q_psi, p.q_v, 1e-3])
            R = np.diag([p.r_delta + p.r_ddelta, p.r_a + p.r_da])
            try:
                P = solve_discrete_are(Ad, Bd, Q, R)
            except Exception:
                P = Q * 10.0
            self._P_cache[key] = 0.5 * (P + P.T)
        return self._P_cache[key]

    # ------------------------------------------------------------ solve
    def solve(self, x_bar: np.ndarray, u_prev: np.ndarray, path: ReferencePath, plan,
              corridor_fn, a_bounds: tuple | None = None) -> MPCResult:
        t0 = time.perf_counter()
        p, veh = self.p, self.veh
        N, dt = p.N, p.dt
        a_lo, a_hi = a_bounds if a_bounds is not None else (veh.a_comfort, veh.a_max)
        u_prev = np.asarray(u_prev, float).copy()
        u_prev[1] = float(np.clip(u_prev[1], a_lo, a_hi))
        x0 = x_bar[M_IDX].astype(float)
        if x0[IV] < 0.05:
            # at standstill the realized acceleration is 0 whatever the brake does: starting the
            # jerk ramp from a negative "previous" acceleration makes the QP ill-conditioned
            u_prev[1] = max(u_prev[1], 0.0)

        Ad, Bd, Ed, cd, kap0 = self.linear_model(x_bar, u_prev, path)
        v_lin = max(float(x_bar[V]), p.v_lin_min)
        Pterm = self._terminal_P(Ad, Bd, v_lin, kap0)

        # ---- predicted progress along the horizon
        # previous solution (shifted) if available, otherwise ramp towards v_ref
        s_bar = np.empty(N + 1)
        s_bar[0] = x_bar[S]
        use_last = self._last is not None and self._fallback_count == 0
        v = float(x_bar[V])
        for k in range(N):
            if use_last:
                v = float(self._last.x_pred[min(k + 1, N), IV])
            else:
                v = max(min(float(plan.v_ref(s_bar[k])), v + a_hi * dt), 0.0)
            s_bar[k + 1] = s_bar[k] + max(v, 0.0) * dt
        d_ref, e_ref, dff, v_ref = plan.reference(s_bar)
        kap = np.asarray(path.kappa(s_bar)) * np.ones(N + 1)
        lo, hi = corridor_fn(s_bar)
        half = 0.5 * veh.width + veh.l_front * np.abs(np.sin(e_ref))
        lo, hi = np.asarray(lo) + half, np.asarray(hi) - half
        bad = lo > hi
        mid = 0.5 * (lo + hi)
        lo, hi = np.where(bad, mid, lo), np.where(bad, mid, hi)

        # ---- variable layout
        nX, nU, nE = NXM * N, NUM * N, N
        n = nX + nU + 2 * nE
        ix = lambda k: (k - 1) * NXM          # k = 1..N
        iu = lambda k: nX + NUM * k           # k = 0..N-1
        ie = lambda k: nX + nU + (k - 1)      # k = 1..N   corridor slack
        iw = lambda k: nX + nU + nE + (k - 1) # k = 1..N   v >= 0 slack

        # ---- cost
        P = np.zeros((n, n)); q = np.zeros(n)
        Qs = np.array([p.q_d, p.q_psi, p.q_v, 0.0])
        for k in range(1, N + 1):
            r = np.array([d_ref[k], e_ref[k], v_ref[k], dff[k]])
            j = ix(k)
            if k < N:
                for i in range(NXM):
                    P[j + i, j + i] += 2 * Qs[i]
                    q[j + i] += -2 * Qs[i] * r[i]
            else:
                P[j:j + NXM, j:j + NXM] += 2 * Pterm
                q[j:j + NXM] += -2 * Pterm @ r
            for e in (ie(k), iw(k)):
                P[e, e] += 2 * p.rho2
                q[e] += p.rho1
        for k in range(N):
            j = iu(k)
            P[j, j] += 2 * p.r_delta; q[j] += -2 * p.r_delta * dff[k]
            P[j + 1, j + 1] += 2 * p.r_a
            for off, w in ((0, p.r_ddelta), (1, p.r_da)):
                P[j + off, j + off] += 2 * w
                if k == 0:
                    q[j + off] += -2 * w * u_prev[off]
                else:
                    jp = iu(k - 1) + off
                    P[jp, jp] += 2 * w
                    P[j + off, jp] -= 2 * w
                    P[jp, j + off] -= 2 * w

        # ---- constraints
        rows, lo_b, up_b = [], [], []

        def add(row_entries, l, u):
            rows.append(row_entries); lo_b.append(l); up_b.append(u)

        # dynamics
        for k in range(N):
            rhs = Ed * kap[k] + cd
            if k == 0:
                rhs = rhs + Ad @ x0
            for i in range(NXM):
                ent = {ix(k + 1) + i: 1.0}
                if k > 0:
                    for jj in range(NXM):
                        ent[ix(k) + jj] = ent.get(ix(k) + jj, 0.0) - Ad[i, jj]
                for jj in range(NUM):
                    ent[iu(k) + jj] = ent.get(iu(k) + jj, 0.0) - Bd[i, jj]
                add(ent, rhs[i], rhs[i])
        rate = veh.tau_delta * veh.delta_rate_max
        jerk = veh.jerk_max * dt
        for k in range(1, N + 1):
            j = ix(k)
            add({j + IV: 1.0}, -np.inf, max(veh.v_max, float(x0[IV])))
            add({j + IV: 1.0, iw(k): 1.0}, 0.0, np.inf)
            add({iw(k): 1.0}, 0.0, np.inf)
            add({j + IDL: 1.0}, veh.delta_min, veh.delta_max)
            add({j + ID: 1.0, ie(k): 1.0}, lo[k], np.inf)
            add({j + ID: 1.0, ie(k): -1.0}, -np.inf, hi[k])
            add({ie(k): 1.0}, 0.0, np.inf)
        for k in range(N):
            j = iu(k)
            if k == 0:
                dl = max(veh.delta_min, x0[IDL] - rate); du = min(veh.delta_max, x0[IDL] + rate)
                if dl > du:
                    dl = du = float(np.clip(x0[IDL], veh.delta_min, veh.delta_max))
                al = max(a_lo, u_prev[1] - jerk); au = min(a_hi, u_prev[1] + jerk)
                add({j: 1.0}, dl, du)
                add({j + 1: 1.0}, al, au)
            else:
                add({j: 1.0}, veh.delta_min, veh.delta_max)
                add({j + 1: 1.0}, a_lo, a_hi)
                add({j: 1.0, ix(k) + IDL: -1.0}, -rate, rate)
                add({j + 1: 1.0, iu(k - 1) + 1: -1.0}, -jerk, jerk)

        ri, ci, vv = [], [], []
        for r_i, ent in enumerate(rows):
            for c_i, val in ent.items():
                ri.append(r_i); ci.append(c_i); vv.append(val)
        Acon = sp.csc_matrix((vv, (ri, ci)), shape=(len(rows), n))
        l = np.array(lo_b, float); u = np.array(up_b, float)

        solver = osqp.OSQP()
        solver.setup(sp.triu(sp.csc_matrix(P), format="csc"), q, Acon, l, u, verbose=False,
                     warm_starting=True, polishing=True, eps_abs=1e-4, eps_rel=1e-4,
                     max_iter=10000, time_limit=p.time_budget)
        if self._last is not None:
            z0 = np.zeros(n)
            xs = np.vstack([self._last.x_pred[2:], self._last.x_pred[-1:]])
            us = np.vstack([self._last.u_pred[1:], self._last.u_pred[-1:]])
            z0[:nX] = xs.ravel(); z0[nX:nX + nU] = us.ravel()
            solver.warm_start(x=z0)
        res = solver.solve(raise_error=False)
        status = str(res.info.status)
        ok = res.info.status_val in (osqp.SolverStatus.OSQP_SOLVED,
                                     osqp.SolverStatus.OSQP_SOLVED_INACCURATE) and res.x is not None
        if (not ok and res.info.status_val == osqp.SolverStatus.OSQP_MAX_ITER_REACHED
                and res.x is not None and np.all(np.isfinite(res.x))):
            # the last iterate is usable when it is (nearly) primal and dual feasible
            prim = getattr(res.info, "prim_res", getattr(res.info, "pri_res", np.inf))
            dual = getattr(res.info, "dual_res", getattr(res.info, "dua_res", np.inf))
            if prim < 1e-3 and dual < 1e-2:
                ok, status = True, "solved (max_iter)"
        elapsed = time.perf_counter() - t0
        refs = {"d_ref": d_ref, "e_ref": e_ref, "v_ref": v_ref, "delta_ff": dff, "lo": lo, "hi": hi}

        if ok:
            z = res.x
            xs = np.vstack([x0, z[:nX].reshape(N, NXM)])
            us = z[nX:nX + nU].reshape(N, NUM)
            out = MPCResult(us[0].copy(), xs, us, s_bar, status, elapsed, 0, refs)
            self._last = out
            self._fallback_count = 0
            return out
        return self._fallback(x0, s_bar, status, elapsed, refs)

    def _fallback(self, x0, s_bar, status, elapsed, refs) -> MPCResult:
        self._fallback_count += 1
        last = self._last
        if last is not None and self._fallback_count <= self.p.max_fallback:
            k = self._fallback_count
            us = np.vstack([last.u_pred[k:], np.repeat(last.u_pred[-1:], k, axis=0)])
            return MPCResult(us[0].copy(), last.x_pred, us, s_bar, status, elapsed, k, refs)
        # controlled stop: hold steering, comfortable braking
        u0 = np.array([x0[IDL], self.veh.a_comfort])
        us = np.repeat(u0[None, :], self.p.N, axis=0)
        return MPCResult(u0, np.repeat(x0[None, :], self.p.N + 1, axis=0), us, s_bar, status,
                         elapsed, -1, refs)

    def reset(self) -> None:
        self._last = None
        self._fallback_count = 0
