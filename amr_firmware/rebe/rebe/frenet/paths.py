"""
Reference paths expressed in the *maneuver frame*.

The maneuver frame is local: its origin is the rear axle at the start of the
current maneuver (s = 0) and its x axis points along the initial reference
heading psi0. Nothing here is global; there is no map.

Every path implements :class:`ReferencePath`. ``StraightPath`` is the current
scope. ``TurnPath`` is a placeholder for the future 90 degree turn module.
"""
from __future__ import annotations

import math
from abc import ABC, abstractmethod

import numpy as np


class ReferencePath(ABC):
    """Arc-length parameterized reference curve in the maneuver frame."""

    @property
    @abstractmethod
    def length(self) -> float: ...

    @abstractmethod
    def kappa(self, s): ...

    @abstractmethod
    def dkappa(self, s): ...

    @abstractmethod
    def psi(self, s):
        """Reference heading at s, relative to the frame's x axis (psi(0) = 0)."""

    @abstractmethod
    def point(self, s):
        """(x, y) of the reference curve at s."""

    # -------------------------------------------------------------- conversions
    def to_local(self, s, d):
        """Frenet (s, d) -> local Cartesian (x, y, psi_ref). Vectorized."""
        s = np.asarray(s, float)
        d = np.asarray(d, float)
        x, y = self.point(s)
        ps = self.psi(s)
        return x - d * np.sin(ps), y + d * np.cos(ps), ps

    def from_local(self, x, y, s_guess=0.0, iters: int = 8):
        """
        Local Cartesian -> Frenet by Newton iteration on the projection
        condition, warm-started at ``s_guess``. Generic fallback; subclasses
        with closed forms override it. Vectorized over x, y.
        """
        x = np.asarray(x, float)
        y = np.asarray(y, float)
        s = np.broadcast_to(np.asarray(s_guess, float), x.shape).copy()
        for _ in range(iters):
            px, py = self.point(s)
            ps = self.psi(s)
            tx, ty = np.cos(ps), np.sin(ps)
            ex, ey = x - px, y - py
            along = ex * tx + ey * ty
            lat = -ex * ty + ey * tx
            denom = np.maximum(1.0 - self.kappa(s) * lat, 1e-3)
            s = s + along / denom
        px, py = self.point(s)
        ps = self.psi(s)
        d = -(x - px) * np.sin(ps) + (y - py) * np.cos(ps)
        return s, d


class StraightPath(ReferencePath):
    """kappa = 0. s = x, d = y in the maneuver frame."""

    def __init__(self, length: float = math.inf):
        self._length = length

    @property
    def length(self) -> float:
        return self._length

    def kappa(self, s):
        return np.zeros_like(np.asarray(s, float)) if np.ndim(s) else 0.0

    def dkappa(self, s):
        return self.kappa(s)

    def psi(self, s):
        return self.kappa(s)

    def point(self, s):
        s = np.asarray(s, float)
        return s, np.zeros_like(s)

    def to_local(self, s, d):
        s = np.asarray(s, float)
        d = np.asarray(d, float)
        return s.copy(), d.copy(), np.zeros(np.broadcast(s, d).shape)

    def from_local(self, x, y, s_guess=0.0, iters: int = 0):
        return np.asarray(x, float).copy(), np.asarray(y, float).copy()


class ClothoidPath(ReferencePath):
    """
    Path made of segments with LINEAR curvature in s (clothoids; straights and arcs
    are the special cases k0 = k1). Starts at the frame origin with heading 0.

    segments: list of (length, k0, k1). Heading is analytic; (x, y) are integrated
    once with the midpoint rule on a fine grid (``ds``) and interpolated. Outside
    [0, length] the path continues straight along its end tangents.
    """

    def __init__(self, segments, ds: float = 0.01):
        self.segments = [(float(l), float(k0), float(k1)) for l, k0, k1 in segments if l > 1e-9]
        if not self.segments:
            raise ValueError("ClothoidPath needs at least one segment of positive length")
        lens = np.array([s[0] for s in self.segments])
        self._sb = np.concatenate([[0.0], np.cumsum(lens)])
        k0 = np.array([s[1] for s in self.segments]); k1 = np.array([s[2] for s in self.segments])
        self._k0, self._k1, self._len = k0, k1, lens
        # heading at the start of each segment
        dpsi = k0 * lens + 0.5 * (k1 - k0) * lens
        self._psib = np.concatenate([[0.0], np.cumsum(dpsi)])
        self._length = float(self._sb[-1])
        n = max(int(np.ceil(self._length / ds)), 2)
        s = np.linspace(0.0, self._length, n + 1)
        h = s[1] - s[0]
        pm = self._psi_in(s[:-1] + 0.5 * h)
        self._ts = s
        self._tx = np.concatenate([[0.0], np.cumsum(h * np.cos(pm))])
        self._ty = np.concatenate([[0.0], np.cumsum(h * np.sin(pm))])
        self._psi_end = float(self._psib[-1])
        self._coarse = slice(None, None, max(1, int(round(0.1 / h))))

    # ------------------------------------------------------------------ helpers
    def _seg(self, s):
        return np.clip(np.searchsorted(self._sb, s, side="right") - 1, 0, len(self.segments) - 1)

    def _psi_in(self, s):
        i = self._seg(s)
        sig = s - self._sb[i]
        return self._psib[i] + self._k0[i] * sig + 0.5 * (self._k1[i] - self._k0[i]) * sig**2 / self._len[i]

    @staticmethod
    def _out(v, scalar):
        return float(v) if scalar else v

    @property
    def length(self) -> float:
        return self._length

    # ------------------------------------------------------------------ interface
    def kappa(self, s):
        sc = np.ndim(s) == 0
        s = np.asarray(s, float)
        i = self._seg(s)
        sig = np.clip(s - self._sb[i], 0.0, self._len[i])
        k = self._k0[i] + (self._k1[i] - self._k0[i]) * sig / self._len[i]
        k = np.where(s < 0, self._k0[0], np.where(s > self._length, self._k1[-1], k))
        return self._out(k, sc)

    def dkappa(self, s):
        sc = np.ndim(s) == 0
        s = np.asarray(s, float)
        i = self._seg(s)
        dk = (self._k1[i] - self._k0[i]) / self._len[i]
        dk = np.where((s < 0) | (s > self._length), 0.0, dk)
        return self._out(dk, sc)

    def psi(self, s):
        sc = np.ndim(s) == 0
        s = np.asarray(s, float)
        p = self._psi_in(np.clip(s, 0.0, self._length))
        p = np.where(s < 0, self._k0[0] * s, p)
        p = np.where(s > self._length, self._psi_end + self._k1[-1] * (s - self._length), p)
        return self._out(p, sc)

    def point(self, s):
        sc = np.ndim(s) == 0
        s = np.asarray(s, float)
        x = np.interp(s, self._ts, self._tx)
        y = np.interp(s, self._ts, self._ty)
        before, after = s < 0, s > self._length
        x = np.where(before, s, x)            # heading 0 at the start
        y = np.where(before, 0.0, y)
        ex = self._length
        x = np.where(after, self._tx[-1] + (s - ex) * np.cos(self._psi_end), x)
        y = np.where(after, self._ty[-1] + (s - ex) * np.sin(self._psi_end), y)
        return (float(x), float(y)) if sc else (x, y)

    def from_local(self, x, y, s_guess=None, iters: int = 4):
        """Global nearest point on a 0.1 m grid (robust on curves), then Newton."""
        sc = np.ndim(x) == 0
        x = np.atleast_1d(np.asarray(x, float)); y = np.atleast_1d(np.asarray(y, float))
        cs, cx, cy = self._ts[self._coarse], self._tx[self._coarse], self._ty[self._coarse]
        s0 = np.empty(x.shape)
        for k0 in range(0, x.size, 256):
            sl = slice(k0, k0 + 256)
            d2 = (x[sl, None] - cx[None, :]) ** 2 + (y[sl, None] - cy[None, :]) ** 2
            s0[sl] = cs[np.argmin(d2, axis=1)]
        # points beyond the ends project onto the straight extensions
        s0 = np.where(s0 <= 0.0, np.minimum(x, 0.0), s0)
        s, d = super().from_local(x, y, s_guess=s0, iters=iters)
        if sc:
            return float(s[0]), float(d[0])
        return s, d


class TurnPath(ClothoidPath):
    """
    90 degree (or ``angle``) turn in the maneuver frame, s = 0 at the start of
    the turn routine:

        straight-in (l_in) -> clothoid (L_c, kappa 0 -> +-1/R) -> arc (R)
        -> clothoid (+-1/R -> 0) -> straight-out (l_out)

    direction = +1 turns left, -1 turns right. Arc length = R*angle - L_c
    (each clothoid turns L_c / (2R)).
    """

    def __init__(self, radius: float, clothoid_length: float, direction: int = 1,
                 angle: float = math.pi / 2, l_in: float = 0.0, l_out: float = 15.0):
        R, Lc = float(radius), float(clothoid_length)
        if Lc > R * angle + 1e-9:
            raise ValueError("clothoid too long for this radius/angle")
        k = float(np.sign(direction)) / R
        self.radius, self.clothoid_length, self.direction, self.angle = R, Lc, int(np.sign(direction)), angle
        self.l_in, self.l_out = float(l_in), float(l_out)
        self.arc_length = R * angle - Lc
        self.s_turn_start = self.l_in
        self.s_turn_end = self.l_in + 2 * Lc + self.arc_length
        super().__init__([(l_in, 0.0, 0.0), (Lc, 0.0, k), (self.arc_length, k, k),
                          (Lc, k, 0.0), (l_out, 0.0, 0.0)])

    @staticmethod
    def tangent_length(radius: float, clothoid_length: float, angle: float = math.pi / 2) -> float:
        """
        Distance from the clothoid start to the intersection point (IP) of the
        entry and exit tangents, measured along the entry line.
        """
        p = TurnPath(radius, clothoid_length, 1, angle, 0.0, 1.0)
        xe, ye = p.point(p.s_turn_end)
        # exit line: (xe, ye) + t (cos a, sin a); intersect with y = 0
        t = -ye / math.sin(angle)
        return xe + t * math.cos(angle)
