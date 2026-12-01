"""
Module 1 — EKF state estimation in the Frenet (maneuver) frame.

    x = [s, d, e_psi, v, delta, b_w]
    predict: RK4 mean, F = I + A dt + A^2 dt^2 / 2, Qd = (B Su B^T + Qm) dt
    update : any MeasurementModel (h, H, R), chi^2 gating, Joseph form
"""
from __future__ import annotations

from collections import defaultdict
from dataclasses import dataclass

import numpy as np

from ..config import Params
from ..frenet import (BW, D, DELTA, EPSI, NX, S, V, FrameShift, FrenetKinematicModel,
                      ReferencePath, StraightPath, wrap_angle)
from .measurements import MeasurementContext, MeasurementModel


@dataclass
class UpdateResult:
    accepted: bool
    nis: float                  # normalized innovation squared
    innovation: np.ndarray
    reason: str = ""


class EKF:
    def __init__(self, params: Params, path: ReferencePath | None = None,
                 x0: np.ndarray | None = None, P0: np.ndarray | None = None, t0: float = 0.0):
        self.params = params
        self.cfg = params.ekf
        self.model = FrenetKinematicModel(params.vehicle)
        self.ctx = MeasurementContext(path=path or StraightPath(),
                                      wheelbase=params.vehicle.wheelbase)
        self.x = np.zeros(NX) if x0 is None else np.asarray(x0, float).copy()
        self.P = np.diag(np.square(self.cfg.sigma0)) if P0 is None else np.asarray(P0, float).copy()
        self.t = float(t0)
        self.u = np.zeros(2)
        self.stats = defaultdict(lambda: {"accepted": 0, "rejected": 0, "dropped": 0})

        q = self.cfg.q_model
        self._Qm = np.diag([q[0], q[1], q[2], 0.0, 0.0, self.cfg.sigma_bias_rw**2])
        self._Su = np.diag([self.cfg.sigma_delta_cmd**2, self.cfg.sigma_a**2])

    # ------------------------------------------------------------------ helpers
    @property
    def path(self) -> ReferencePath:
        return self.ctx.path

    def _kappa(self, s):
        return float(self.path.kappa(s))

    def set_command(self, u: np.ndarray) -> None:
        """Effective command (after mapping/quantization), held until the next call."""
        self.u = np.asarray(u, float).copy()

    # ------------------------------------------------------------------ predict
    def _predict_step(self, dt: float) -> None:
        x, u = self.x, self.u
        lin = self.model.jacobians(x, u, self._kappa(x[S]), float(self.path.dkappa(x[S])))
        A = lin.A
        F = np.eye(NX) + A * dt + 0.5 * (A @ A) * dt * dt
        Qd = (lin.B @ self._Su @ lin.B.T + self._Qm) * dt
        self.x = self.model.rk4(x, u, self._kappa, dt)
        self.x[V] = max(self.x[V], 0.0)          # forward-only vehicle
        self.x[EPSI] = float(wrap_angle(self.x[EPSI]))
        self.P = F @ self.P @ F.T + Qd
        self.P = 0.5 * (self.P + self.P.T)

    def predict_to(self, t: float) -> None:
        remaining = t - self.t
        while remaining > 1e-9:
            dt = min(self.cfg.dt, remaining)
            self._predict_step(dt)
            remaining -= dt
        self.t = max(self.t, t)

    def predict_ahead(self, horizon: float) -> np.ndarray:
        """Mean prediction ``horizon`` seconds ahead with the held command (no P)."""
        x = self.x.copy()
        remaining = horizon
        while remaining > 1e-9:
            dt = min(self.cfg.dt, remaining)
            x = self.model.rk4(x, self.u, self._kappa, dt)
            x[V] = max(x[V], 0.0)
            remaining -= dt
        return x

    # ------------------------------------------------------------------ update
    def update(self, meas: MeasurementModel, z, t: float | None = None) -> UpdateResult:
        z = np.atleast_1d(np.asarray(z, float))
        st = self.stats[meas.name]
        if t is not None:
            if t < self.t - self.cfg.out_of_order_window:
                st["dropped"] += 1
                return UpdateResult(False, np.nan, np.zeros_like(z), "too old")
            if t > self.t:
                self.predict_to(t)
            # slightly old measurements (< window) are applied at the current time

        H = meas.H(self.x, self.ctx)
        y = z - meas.h(self.x, self.ctx)
        for i in meas.angle_idx:
            y[i] = wrap_angle(y[i])
        Sm = H @ self.P @ H.T + meas.R
        Sinv = np.linalg.inv(Sm)
        nis = float(y @ Sinv @ y)
        if meas.gate is not None and nis > meas.gate:
            st["rejected"] += 1
            return UpdateResult(False, nis, y, "gated")

        K = self.P @ H.T @ Sinv
        self.x = self.x + K @ y
        self.x[V] = max(self.x[V], 0.0)
        self.x[EPSI] = float(wrap_angle(self.x[EPSI]))
        IKH = np.eye(NX) - K @ H
        self.P = IKH @ self.P @ IKH.T + K @ meas.R @ K.T
        self.P = 0.5 * (self.P + self.P.T)
        st["accepted"] += 1
        return UpdateResult(True, nis, y)

    # ------------------------------------------------------------------ frame reset
    def reset_frame(self, s0: float | None = None, d0: float = 0.0,
                    new_path: ReferencePath | None = None) -> FrameShift:
        """
        Start a new maneuver: s <- s - s0 (default s0 = current s, so s = 0),
        d <- d - d0. The new origin is defined at the estimate, so P_ss is set
        to a small value and the s cross-covariances are cleared.
        """
        s0 = float(self.x[S]) if s0 is None else float(s0)
        dpsi = float(self.path.psi(s0))
        self.x[S] -= s0
        self.x[D] -= d0
        self.P[S, :] = 0.0
        self.P[:, S] = 0.0
        self.P[S, S] = self.cfg.sigma_s_reset**2
        self.ctx.psi0 = float(wrap_angle(self.ctx.psi0 + dpsi))
        if new_path is not None:
            self.ctx.path = new_path
        return FrameShift(s0=s0, d0=d0, dpsi=dpsi)

    # ------------------------------------------------------------------ misc
    def std(self) -> np.ndarray:
        return np.sqrt(np.clip(np.diag(self.P), 0.0, None))

    def snapshot(self) -> dict:
        return {"t": self.t, "x": self.x.copy(), "std": self.std()}
