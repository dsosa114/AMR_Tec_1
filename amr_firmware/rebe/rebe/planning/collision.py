"""
Footprint and collision checking in the maneuver frame.

The vehicle body (rear axle origin) is covered by ``n`` circles along its axis.
Collision with object j when, for any circle,
    |p_c - p_j| < r_c + r_j + r_safe_j + inflate
r_safe is a single adjustable parameter (planner.r_safe for obstacles,
planner.r_safe_cone for cones).
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from ..config import VehicleParams
from ..frenet import ReferencePath, StraightPath


class Footprint:
    def __init__(self, vehicle: VehicleParams, n: int = 3):
        Ltot = vehicle.length
        seg = Ltot / n
        self.offsets = -vehicle.l_rear + seg * (np.arange(n) + 0.5)
        self.radius = float(np.hypot(0.5 * seg, 0.5 * vehicle.width))

    def centers(self, s, d, epsi, path: ReferencePath):
        """Circle centers (n_samples, n_circles, 2) in local Cartesian."""
        x, y, ps = path.to_local(s, d)
        h = np.asarray(ps) + np.asarray(epsi)
        cx = x[:, None] + self.offsets[None, :] * np.cos(h)[:, None]
        cy = y[:, None] + self.offsets[None, :] * np.sin(h)[:, None]
        return np.stack([cx, cy], axis=-1)

    def centers_frenet(self, s, d, epsi, path: ReferencePath):
        c = self.centers(s, d, epsi, path)
        if isinstance(path, StraightPath):
            return c[..., 0], c[..., 1]
        sg = np.asarray(s)[:, None] + self.offsets[None, :]
        cs, cd = path.from_local(c[..., 0].ravel(), c[..., 1].ravel(), s_guess=sg.ravel())
        return cs.reshape(c.shape[:2]), cd.reshape(c.shape[:2])


@dataclass
class CollisionResult:
    collision_free: bool
    first_index: int | None          # first colliding sample
    min_clearance: np.ndarray        # per object [m] (negative = collision)
    blocking_ids: list


def check_objects(fp: Footprint, s, d, epsi, path: ReferencePath,
                  obj_x, obj_y, obj_r, obj_rsafe, obj_ids=(), inflate: float = 0.0) -> CollisionResult:
    """Objects are given in LOCAL Cartesian coordinates of the maneuver frame."""
    if len(obj_x) == 0:
        return CollisionResult(True, None, np.zeros(0), [])
    c = fp.centers(s, d, epsi, path)                                   # (K, n, 2)
    o = np.column_stack([np.ravel(obj_x), np.ravel(obj_y)])            # (M, 2)
    dist = np.linalg.norm(c[:, :, None, :] - o[None, None, :, :], axis=-1)   # (K, n, M)
    need = fp.radius + np.asarray(obj_r) + np.asarray(obj_rsafe) + inflate   # (M,)
    clear = dist.min(axis=1) - need[None, :]                           # (K, M)
    hit = clear < 0.0
    any_hit = hit.any(axis=1)
    first = int(np.argmax(any_hit)) if any_hit.any() else None
    blocking = [obj_ids[j] for j in np.nonzero(hit.any(axis=0))[0]] if len(obj_ids) else []
    return CollisionResult(not any_hit.any(), first, clear.min(axis=0), blocking)


def check_corridor(fp: Footprint, s, d, epsi, path: ReferencePath, corridor_fn):
    """True if every footprint circle stays inside [d_lo(s), d_hi(s)]. Also returns the first violating index."""
    cs, cd = fp.centers_frenet(s, d, epsi, path)
    lo, hi = corridor_fn(cs)
    bad = ((cd - fp.radius) < lo) | ((cd + fp.radius) > hi)
    bad_any = bad.any(axis=1)
    return (not bad_any.any()), (int(np.argmax(bad_any)) if bad_any.any() else None)
