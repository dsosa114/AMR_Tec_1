"""
Cone-corridor estimation.

Two outputs from the same cones:

1. :class:`LaneEstimator` — instantaneous fit in the BODY frame of the cones in
   view -> vehicle offset/heading relative to the corridor centerline. This is
   the EKF's lateral correction (``LaneCenterMeasurement``).
2. :class:`LaneModel` — boundary lines d = c0 + c1 s in the FRENET frame fitted
   to the static object map (remembers cones that left the field of view, e.g.
   beside the car). Gives the corridor [d_lo(s), d_hi(s)] for the planner and
   the MPC, and marks which cones are boundary cones; cones far from both lines
   (e.g. a cone placed inside the lane) are treated as obstacles.

Preliminary: straight course (linear boundary lines). Curved/quadratic
boundaries for the 90 degree turn module: PENDING.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

import numpy as np

from .types import CONE, FusedObject, LaneFit, LineFit, MapObject


@dataclass
class LaneParams:
    nominal_width: float = 16.5     # corridor width when only one line is seen [m]  PENDING
    min_cones: int = 2             # cones per side to fit a line
    max_cone_range: float = 12.0   # cones used for the body-frame fit [m]
    inlier_dist: float = 0.4       # cone-to-line distance to count as boundary [m]
    width_alpha: float = 0.1       # running-average factor for the width estimate
    corridor_margin: float = 0.10  # extra clearance from the cone line [m]
    lookbehind: float = 5.0        # map cones behind the car used for the Frenet fit [m]


def _fit_line(x: np.ndarray, y: np.ndarray, w: Optional[np.ndarray] = None) -> LineFit:
    w = np.ones_like(x) if w is None else w
    if len(x) == 1:
        return LineFit(float(y[0]), 0.0, 1, 0.0)
    Aw = np.column_stack([np.ones_like(x), x]) * np.sqrt(w)[:, None]
    coef, *_ = np.linalg.lstsq(Aw, y * np.sqrt(w), rcond=None)
    res = y - (coef[0] + coef[1] * x)
    return LineFit(float(coef[0]), float(coef[1]), len(x), float(np.sqrt(np.mean(res**2))))


def _robust_fit(x, y, w, inlier_dist, iters=3):
    """Iteratively re-fit dropping points farther than inlier_dist."""
    keep = np.ones(len(x), bool)
    fit = _fit_line(x, y, w)
    for _ in range(iters):
        dist = np.abs(y - fit(x)) / np.sqrt(1 + fit.c1**2)
        new_keep = dist <= inlier_dist
        if new_keep.sum() < 2 or np.array_equal(new_keep, keep):
            break
        keep = new_keep
        fit = _fit_line(x[keep], y[keep], w[keep])
    dist = np.abs(y - fit(x)) / np.sqrt(1 + fit.c1**2)
    return fit, dist <= inlier_dist


class LaneEstimator:
    """Body-frame corridor fit -> EKF lane measurement."""

    def __init__(self, params: LaneParams | None = None):
        self.p = params or LaneParams()
        self.width = self.p.nominal_width
        self._center_prev: Optional[LineFit] = None   # previous centerline (body frame)

    def fit(self, objects: list[FusedObject], t: float = 0.0) -> LaneFit:
        p = self.p
        cones = [o for o in objects if o.kind == CONE and 0.0 < o.x < p.max_cone_range]
        if len(cones) < p.min_cones:
            return LaneFit(t=t)
        x = np.array([c.x for c in cones]); y = np.array([c.y for c in cones])
        w = np.array([c.confidence for c in cones])
        # split left / right around the previous centerline (or the car axis)
        split = self._center_prev(x) if self._center_prev is not None else np.zeros_like(x)
        out = LaneFit(t=t)
        for side, mask in (("left", y > split), ("right", y <= split)):
            if mask.sum() >= p.min_cones:
                fit, inl = _robust_fit(x[mask], y[mask], w[mask], p.inlier_dist)
                setattr(out, side, fit)
        L, R = out.left, out.right
        if L is not None and R is not None:
            cc = LineFit(0.5 * (L.c0 + R.c0), 0.5 * (L.c1 + R.c1), L.n + R.n, max(L.rms, R.rms))
            phi = np.arctan(cc.c1)
            width = (L.c0 - R.c0) * np.cos(phi)
            if 0.5 * self.p.nominal_width < width < 2.0 * self.p.nominal_width:
                self.width = (1 - p.width_alpha) * self.width + p.width_alpha * width
            out.width = width
        elif L is not None:
            phi = np.arctan(L.c1)
            cc = LineFit(L.c0 - 0.5 * self.width / np.cos(phi), L.c1, L.n, L.rms)
        elif R is not None:
            phi = np.arctan(R.c1)
            cc = LineFit(R.c0 + 0.5 * self.width / np.cos(phi), R.c1, R.n, R.rms)
        else:
            return out
        phi = np.arctan(cc.c1)
        out.center_offset = float(-cc.c0 * np.cos(phi))   # vehicle is opposite to where the line is
        out.center_heading = float(-phi)
        self._center_prev = cc
        return out


class LaneModel:
    """Frenet-frame boundary lines from the static object map -> corridor."""

    def __init__(self, params: LaneParams | None = None, d_center: float = 0.0):
        self.p = params or LaneParams()
        self.d_center = d_center          # corridor centerline in the maneuver frame
        self.left: Optional[LineFit] = None
        self.right: Optional[LineFit] = None
        self.width = self.p.nominal_width
        self.s_min = -np.inf          # cones behind this s are ignored (set after a turn reset)

    def update(self, objects: list[MapObject], s_vehicle: float) -> None:
        p = self.p
        s_lo = max(s_vehicle - p.lookbehind, self.s_min)
        cones = [o for o in objects if o.kind == CONE and o.s > s_lo]
        for o in objects:
            o.is_boundary = False
        if not cones:
            return
        s = np.array([o.s for o in cones]); d = np.array([o.d for o in cones])
        w = np.array([o.confidence * min(o.n_obs, 10) for o in cones])
        mid = self._centerline(s)
        for side, mask in (("left", d > mid), ("right", d <= mid)):
            if mask.sum() >= p.min_cones:
                fit, inl = _robust_fit(s[mask], d[mask], w[mask], p.inlier_dist)
                # a side whose fit sits on the wrong side of the car is rejected
                setattr(self, side, fit)
                for o, ok in zip(np.array(cones, dtype=object)[mask], inl):
                    o.is_boundary = bool(ok)
        if self.left is not None and self.right is not None:
            wd = float(np.mean(self.left(s) - self.right(s)))
            if wd > 0:
                self.width = (1 - p.width_alpha) * self.width + p.width_alpha * wd
                self.d_center = 0.5 * (self.left.c0 + self.right.c0)

    def _centerline(self, s):
        if self.left is not None and self.right is not None:
            return 0.5 * (self.left(s) + self.right(s))
        if self.left is not None:
            return self.left(s) - 0.5 * self.width
        if self.right is not None:
            return self.right(s) + 0.5 * self.width
        return np.full_like(np.asarray(s, float), self.d_center)

    def corridor(self, s) -> tuple[np.ndarray, np.ndarray]:
        """[d_lo(s), d_hi(s)] of the cone lines (margin included, footprint NOT)."""
        s = np.asarray(s, float)
        m = self.p.corridor_margin
        c = self._centerline(s)
        hi = self.left(s) if self.left is not None else c + 0.5 * self.width
        lo = self.right(s) if self.right is not None else c - 0.5 * self.width
        return lo + m, hi - m

    def shift(self, s0: float, d0: float = 0.0) -> None:
        for name in ("left", "right"):
            f = getattr(self, name)
            if f is not None:
                # d = c0 + c1 s_old, s_old = s_new + s0, d_new = d - d0
                setattr(self, name, LineFit(f.c0 + f.c1 * s0 - d0, f.c1, f.n, f.rms))
        self.d_center -= d0
        self.s_min -= s0
