"""
Coordinate transforms between the vehicle body frame, the local Cartesian
maneuver frame and the Frenet frame, plus the maneuver frame reset.

Body frame: origin at the rear axle, x forward, y left.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .model import D, EPSI, S
from .paths import ReferencePath, StraightPath


@dataclass
class FrameShift:
    """Applied at a maneuver start: s_new = s_old - s0, d_new = d_old - d0."""
    s0: float
    d0: float = 0.0
    dpsi: float = 0.0     # heading of the old reference at s0 (0 on straights)


@dataclass
class Extrinsics:
    """Sensor pose in the body frame (rear axle). PENDING per sensor."""
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0

    def to_body(self, pts_sensor: np.ndarray) -> np.ndarray:
        pts = np.atleast_2d(np.asarray(pts_sensor, float))
        c, s = np.cos(self.yaw), np.sin(self.yaw)
        xb = self.x + c * pts[:, 0] - s * pts[:, 1]
        yb = self.y + s * pts[:, 0] + c * pts[:, 1]
        return np.column_stack([xb, yb])


def vehicle_local_pose(x_hat: np.ndarray, path: ReferencePath):
    """Rear-axle pose (x, y, psi) in the maneuver frame from the Frenet state."""
    xl, yl, ps = path.to_local(x_hat[S], x_hat[D])
    return float(xl), float(yl), float(ps + x_hat[EPSI])


def body_to_local(pts_body: np.ndarray, x_hat: np.ndarray, path: ReferencePath) -> np.ndarray:
    xv, yv, pv = vehicle_local_pose(x_hat, path)
    pts = np.atleast_2d(np.asarray(pts_body, float))
    c, s = np.cos(pv), np.sin(pv)
    return np.column_stack([xv + c * pts[:, 0] - s * pts[:, 1],
                            yv + s * pts[:, 0] + c * pts[:, 1]])


def local_to_body(pts_local: np.ndarray, x_hat: np.ndarray, path: ReferencePath) -> np.ndarray:
    xv, yv, pv = vehicle_local_pose(x_hat, path)
    pts = np.atleast_2d(np.asarray(pts_local, float))
    dx, dy = pts[:, 0] - xv, pts[:, 1] - yv
    c, s = np.cos(pv), np.sin(pv)
    return np.column_stack([c * dx + s * dy, -s * dx + c * dy])


def body_to_frenet(pts_body: np.ndarray, x_hat: np.ndarray, path: ReferencePath):
    """Body-frame points -> (s, d) arrays in the maneuver frame."""
    loc = body_to_local(pts_body, x_hat, path)
    if isinstance(path, StraightPath):
        return loc[:, 0].copy(), loc[:, 1].copy()
    s_guess = x_hat[S] + np.atleast_2d(np.asarray(pts_body, float))[:, 0]
    return path.from_local(loc[:, 0], loc[:, 1], s_guess=s_guess)


def frenet_to_body(s, d, x_hat: np.ndarray, path: ReferencePath) -> np.ndarray:
    """(s, d) samples (e.g. a planner candidate) -> body frame, for overlays."""
    xl, yl, _ = path.to_local(s, d)
    return local_to_body(np.column_stack([np.ravel(xl), np.ravel(yl)]), x_hat, path)
