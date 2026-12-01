"""
Static object map.

Objects are stored in the LOCAL Cartesian coordinates of the current maneuver
frame (origin = rear axle at s = 0, x along the initial reference heading).
A frame reset is then a rigid transform, exact on any reference path; Frenet
(s, d) is derived on demand with the path's projection (``refresh``).

Obstacles are static, so detections are accumulated: nearest-neighbour
association within ``assoc_gate`` and an inverse-variance running mean. An
object that is inside the field of view but has not been detected for
``forget_time`` is removed (this is how "the obstacle is gone" is detected).
Objects outside the field of view (e.g. beside the car while passing) are kept
until they are behind the vehicle.
"""
from __future__ import annotations

import itertools

import numpy as np

from ..config import PerceptionParams
from ..frenet import ReferencePath, StraightPath, body_to_local, local_to_body
from .types import FusedObject, MapObject


class ObjectMap:
    def __init__(self, params: PerceptionParams, behind_keep: float = 10.0):
        self.p = params
        self.behind_keep = behind_keep
        self.objects: list[MapObject] = []
        self._ids = itertools.count()

    # ------------------------------------------------------------ update
    def update(self, detections: list[FusedObject], t: float, x_hat, path: ReferencePath) -> None:
        if detections:
            pts = np.array([[o.x, o.y] for o in detections])
            loc = body_to_local(pts, x_hat, path)
            rng = np.hypot(pts[:, 0], pts[:, 1])
            for o, (xl, yl), ri in zip(detections, loc, rng):
                # far detections are less reliable: heading error grows into lateral error
                sig = o.sigma + self.p.sigma_per_meter * ri
                self._associate(o, float(xl), float(yl), t, 1.0 / sig**2)
        self._prune(t, x_hat, path)
        self.refresh(path)

    def _associate(self, o: FusedObject, x: float, y: float, t: float, w: float) -> None:
        best, best_dist = None, self.p.assoc_gate
        for m in self.objects:
            dist = np.hypot(m.x - x, m.y - y)
            if dist < best_dist:
                best, best_dist = m, dist
        if best is None:
            m = MapObject(next(self._ids), 0.0, 0.0, o.radius, o.kind, o.confidence, 1, t, t,
                          weight=w, x=x, y=y)
            self.objects.append(m)
            return
        # weighted running mean, memory bounded so the estimate can still follow drift
        W = min(best.weight, self.p.weight_memory * w)
        best.x = (W * best.x + w * x) / (W + w)
        best.y = (W * best.y + w * y) / (W + w)
        best.weight = W + w
        best.radius = max(best.radius, o.radius)
        if o.confidence > best.confidence and o.kind != best.kind:
            best.kind = o.kind
        best.confidence = 1.0 - (1.0 - best.confidence) * (1.0 - 0.3 * o.confidence)
        best.n_obs += 1
        best.last_seen = t

    def body_coords(self, x_hat, path: ReferencePath) -> np.ndarray:
        if not self.objects:
            return np.zeros((0, 2))
        return local_to_body(np.array([[m.x, m.y] for m in self.objects]), x_hat, path)

    def in_fov(self, obj: MapObject, x_hat, path: ReferencePath, margin: float = 0.0) -> bool:
        b = local_to_body(np.array([[obj.x, obj.y]]), x_hat, path)[0]
        return self._in_fov_body(b, margin)

    def _in_fov_body(self, b, margin: float = 0.0) -> bool:
        rng = np.hypot(b[0], b[1])
        return (b[0] > 0.5 and rng < self.p.fov_range - margin
                and abs(np.arctan2(b[1], b[0])) < self.p.fov_half_angle - 0.05)

    def _prune(self, t: float, x_hat, path: ReferencePath) -> None:
        if not self.objects:
            return
        body = self.body_coords(x_hat, path)
        keep = []
        for m, b in zip(self.objects, body):
            if b[0] < -self.behind_keep:
                continue
            if t - m.last_seen > self.p.forget_time and self._in_fov_body(b, margin=1.0):
                continue
            keep.append(m)
        self.objects = keep

    # ------------------------------------------------------------ frames
    def refresh(self, path: ReferencePath) -> None:
        """Recompute Frenet (s, d) of every object on ``path``."""
        if not self.objects:
            return
        x = np.array([m.x for m in self.objects]); y = np.array([m.y for m in self.objects])
        if isinstance(path, StraightPath):
            s, d = x, y
        else:
            s, d = path.from_local(x, y, s_guess=x)
        for m, si, di in zip(self.objects, np.atleast_1d(s), np.atleast_1d(d)):
            m.s, m.d = float(si), float(di)

    def transform(self, xo: float, yo: float, psio: float) -> None:
        """New frame origin (xo, yo) and heading psio, expressed in the old local frame."""
        c, s = np.cos(psio), np.sin(psio)
        for m in self.objects:
            dx, dy = m.x - xo, m.y - yo
            m.x, m.y = c * dx + s * dy, -s * dx + c * dy

    def shift(self, s0: float, d0: float = 0.0) -> None:
        """Straight-path frame reset (kept for compatibility)."""
        self.transform(s0, d0, 0.0)
        for m in self.objects:
            m.s, m.d = m.x, m.y

    def confirmed(self) -> list[MapObject]:
        """Objects seen at least ``min_obs_confirm`` times (single noisy detections are tentative)."""
        return [m for m in self.objects if m.n_obs >= self.p.min_obs_confirm]

    def arrays(self, kinds=None, confirmed_only: bool = True):
        src = self.confirmed() if confirmed_only else self.objects
        objs = [m for m in src if kinds is None or m.kind in kinds]
        if not objs:
            z = np.zeros(0)
            return z, z, z, []
        return (np.array([m.s for m in objs]), np.array([m.d for m in objs]),
                np.array([m.radius for m in objs]), objs)

    def local_arrays(self, kinds=None, confirmed_only: bool = True):
        src = self.confirmed() if confirmed_only else self.objects
        objs = [m for m in src if kinds is None or m.kind in kinds]
        if not objs:
            z = np.zeros(0)
            return z, z, z, []
        return (np.array([m.x for m in objs]), np.array([m.y for m in objs]),
                np.array([m.radius for m in objs]), objs)
