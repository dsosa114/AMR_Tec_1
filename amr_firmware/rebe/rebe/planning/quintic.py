"""
Quintic lateral profile d(sigma), sigma = s - s0 in [0, S], parameterized in
ARC LENGTH (geometry independent of speed, well defined at v = 0).

Boundary conditions: d(0)=d0, d'(0)=d0p, d''(0)=d0pp, d(S)=df, d'(S)=0, d''(S)=0.
For sigma > S the profile holds d = df.
"""
from __future__ import annotations

import math

import numpy as np


class QuinticProfile:
    def __init__(self, s0: float, S: float, d0: float, d0p: float, d0pp: float, df: float):
        if S <= 0:
            raise ValueError("quintic length must be positive")
        self.s0, self.S, self.df = float(s0), float(S), float(df)
        a0, a1, a2 = d0, d0p, 0.5 * d0pp
        M = np.array([[S**3, S**4, S**5],
                      [3 * S**2, 4 * S**3, 5 * S**4],
                      [6 * S, 12 * S**2, 20 * S**3]])
        rhs = np.array([df - a0 - a1 * S - a2 * S**2, -a1 - 2 * a2 * S, -2 * a2])
        a3, a4, a5 = np.linalg.solve(M, rhs)
        self.a = np.array([a0, a1, a2, a3, a4, a5])

    def eval(self, s):
        """Returns d, d', d'', d''' at arc length(s) s (absolute, not sigma)."""
        s = np.asarray(s, float)
        sig = np.clip(s - self.s0, 0.0, self.S)
        a = self.a
        d = a[0] + sig * (a[1] + sig * (a[2] + sig * (a[3] + sig * (a[4] + sig * a[5]))))
        d1 = a[1] + sig * (2 * a[2] + sig * (3 * a[3] + sig * (4 * a[4] + sig * 5 * a[5])))
        d2 = 2 * a[2] + sig * (6 * a[3] + sig * (12 * a[4] + sig * 20 * a[5]))
        d3 = 6 * a[3] + sig * (24 * a[4] + sig * 60 * a[5])
        beyond = (s - self.s0) > self.S
        d = np.where(beyond, self.df, d)
        d1 = np.where(beyond, 0.0, d1)
        d2 = np.where(beyond, 0.0, d2)
        d3 = np.where(beyond, 0.0, d3)
        return d, d1, d2, d3


def min_lane_change_length(delta_d: float, kappa_max: float, delta_rate_max: float,
                           wheelbase: float, v: float, eta: float, s_min: float) -> float:
    """
    Shortest rest-to-rest quintic for a lateral shift ``delta_d`` that respects
        |d''|max  = (10/sqrt 3) |dd| / S^2  <= eta * kappa_max
        |d'''|max = 60 |dd| / S^3,  L v d''' <= eta * delta_rate_max
    """
    dd = abs(delta_d)
    if dd < 1e-6:
        return s_min
    s_k = math.sqrt((10.0 / math.sqrt(3.0)) * dd / (eta * kappa_max))
    s_r = (60.0 * dd * wheelbase * max(v, 1e-3) / (eta * delta_rate_max)) ** (1.0 / 3.0)
    return max(s_k, s_r, s_min)


def trajectory_curvature(d, d1, d2, kappa_ref=0.0, dkappa_ref=0.0):
    """Curvature of the Frenet trajectory (Werling form; d''/(1+d'^2)^1.5 when kappa_ref = 0)."""
    one = 1.0 - kappa_ref * d
    theta = np.arctan2(d1, one)
    ct, tt = np.cos(theta), np.tan(theta)
    return (((d2 + (dkappa_ref * d + kappa_ref * d1) * tt) * ct**2 / one) + kappa_ref) * ct / one
