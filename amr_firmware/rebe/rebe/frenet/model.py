"""
Frenet-frame kinematic bicycle model, reference point = rear axle, slip angle = 0.

State  x = [s, d, e_psi, v, delta, b_w]   (EKF order; see the constants below)
Input  u = [delta_cmd, a_cmd]

    s_dot     = v cos(e_psi) / (1 - kappa d)
    d_dot     = v sin(e_psi)
    e_psi_dot = v tan(delta) / L - kappa v cos(e_psi) / (1 - kappa d)
    v_dot     = a_cmd
    delta_dot = (delta_cmd - delta) / tau_delta
    b_w_dot   = 0

kappa = kappa(s) of the reference path. It is passed in explicitly so the model
does not depend on a particular path implementation.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from scipy.linalg import expm

from ..config import VehicleParams

# state indices
S, D, EPSI, V, DELTA, BW = range(6)
NX = 6
# input indices
DCMD, ACC = 0, 1
NU = 2

STATE_NAMES = ("s", "d", "e_psi", "v", "delta", "b_w")
INPUT_NAMES = ("delta_cmd", "a_cmd")

_D_MIN = 1e-3  # guard for 1 - kappa d


def wrap_angle(a):
    """Wrap to (-pi, pi]."""
    return (np.asarray(a) + np.pi) % (2.0 * np.pi) - np.pi


@dataclass
class Linearization:
    A: np.ndarray   # (6, 6)
    B: np.ndarray   # (6, 2)
    E: np.ndarray   # (6,)    d f / d kappa
    c: np.ndarray   # (6,)    affine residual: f(x,u,k) - A x - B u - E k


class FrenetKinematicModel:
    def __init__(self, vehicle: VehicleParams):
        self.p = vehicle

    # ------------------------------------------------------------------ dynamics
    def f(self, x: np.ndarray, u: np.ndarray, kappa: float) -> np.ndarray:
        L, tau = self.p.wheelbase, self.p.tau_delta
        _, d, ep, v, dl, _ = x
        Dn = max(1.0 - kappa * d, _D_MIN)
        sdot = v * np.cos(ep) / Dn
        return np.array([
            sdot,
            v * np.sin(ep),
            v * np.tan(dl) / L - kappa * sdot,
            u[ACC],
            (u[DCMD] - dl) / tau,
            0.0,
        ])

    def yaw_rate(self, x: np.ndarray) -> float:
        """Body yaw rate (what a gyro measures, without bias)."""
        return x[V] * np.tan(x[DELTA]) / self.p.wheelbase

    # ------------------------------------------------------------------ Jacobians
    def jacobians(self, x, u, kappa: float, dkappa: float = 0.0) -> Linearization:
        L, tau = self.p.wheelbase, self.p.tau_delta
        _, d, ep, v, dl, _ = x
        c, sn = np.cos(ep), np.sin(ep)
        Dn = max(1.0 - kappa * d, _D_MIN)

        A = np.zeros((NX, NX))
        # s_dot
        A[S, D] = kappa * v * c / Dn**2
        A[S, EPSI] = -v * sn / Dn
        A[S, V] = c / Dn
        # d_dot
        A[D, EPSI] = v * c
        A[D, V] = sn
        # e_psi_dot
        A[EPSI, D] = -kappa**2 * v * c / Dn**2
        A[EPSI, EPSI] = kappa * v * sn / Dn
        A[EPSI, V] = np.tan(dl) / L - kappa * c / Dn
        A[EPSI, DELTA] = v / (L * np.cos(dl) ** 2)
        # delta_dot
        A[DELTA, DELTA] = -1.0 / tau

        B = np.zeros((NX, NU))
        B[V, ACC] = 1.0
        B[DELTA, DCMD] = 1.0 / tau

        E = np.zeros(NX)
        E[S] = v * c * d / Dn**2
        E[EPSI] = -v * c / Dn**2

        # kappa depends on s along clothoids: chain rule into the s column
        if dkappa != 0.0:
            A[:, S] += E * dkappa

        fx = self.f(x, u, kappa)
        cvec = fx - A @ x - B @ u - E * kappa
        return Linearization(A, B, E, cvec)

    # ------------------------------------------------------------------ integration
    def rk4(self, x, u, kappa_fn, dt: float) -> np.ndarray:
        """One RK4 step; ``kappa_fn(s)`` is evaluated at every stage."""
        k1 = self.f(x, u, kappa_fn(x[S]))
        x2 = x + 0.5 * dt * k1
        k2 = self.f(x2, u, kappa_fn(x2[S]))
        x3 = x + 0.5 * dt * k2
        k3 = self.f(x3, u, kappa_fn(x3[S]))
        x4 = x + dt * k3
        k4 = self.f(x4, u, kappa_fn(x4[S]))
        return x + dt / 6.0 * (k1 + 2 * k2 + 2 * k3 + k4)


def discretize_zoh(A, B, E, c, dt: float):
    """
    Exact zero-order-hold discretization of  x_dot = A x + B u + E kappa + c
    with u, kappa, c constant over the step.

    Returns (Ad, Bd, Ed, cd).
    """
    n, m = B.shape
    M = np.zeros((n + m + 2, n + m + 2))
    M[:n, :n] = A
    M[:n, n:n + m] = B
    M[:n, n + m] = E
    M[:n, n + m + 1] = c
    Phi = expm(M * dt)
    return Phi[:n, :n], Phi[:n, n:n + m], Phi[:n, n + m], Phi[:n, n + m + 1]
