"""
Helpers for the Stereolabs ZED 2i (no SDK dependency: they take plain arrays).

Configure the ZED SDK with ``coordinate_system = RIGHT_HANDED_Z_UP_X_FWD`` and
``coordinate_units = METER`` so camera-frame points are (x forward, y left, z up),
the same convention as the library's body frame.

* Object detection (custom cone detector or the SDK's): object 3D positions
  -> :class:`CameraDetection` with bearing AND stereo range.
* Positional tracking (visual odometry): two consecutive camera poses
  -> body speed v and yaw rate w for ``MasterController.on_visual_odometry``.
  The forward component of the camera's velocity equals the rear axle's speed
  (rigid body, no slip), so the camera's mounting offset does not bias v.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from .types import CONE, CameraDetection


@dataclass
class ZedParams:
    hfov: float = math.radians(110.0)    # horizontal field of view
    max_depth: float = 15.0              # [m]
    min_depth: float = 0.3               # [m]
    depth_rel_error: float = 0.03        # PENDING (depends on resolution / depth mode)


def zed_objects_to_detections(positions, labels=None, confidences=None, t: float = 0.0,
                              params: ZedParams | None = None) -> list[CameraDetection]:
    """
    positions: (N, 3) object centroids in the camera frame [m] (x fwd, y left, z up).
    labels: N strings ("cone", "obstacle", ...); confidences: N values in [0, 1] (or 0-100).
    """
    p = params or ZedParams()
    pos = np.atleast_2d(np.asarray(positions, float))
    out = []
    for i, (x, y, _z) in enumerate(pos):
        if not np.isfinite(x) or not np.isfinite(y):
            continue
        rng = math.hypot(x, y)                      # ground-plane range
        bearing = math.atan2(y, x)
        if not (p.min_depth <= rng <= p.max_depth) or abs(bearing) > 0.5 * p.hfov:
            continue
        lab = labels[i] if labels is not None else CONE
        conf = float(confidences[i]) if confidences is not None else 0.8
        conf = conf / 100.0 if conf > 1.0 else conf
        out.append(CameraDetection(bearing, lab, conf, rng, t))
    return out


def zed_pose_to_odometry(prev_pose, pose):
    """
    prev_pose, pose: (x, y, yaw, t) of the camera in the ZED world frame.
    Returns (v, w): forward speed [m/s] and yaw rate [rad/s], or None if dt <= 0.
    """
    x0, y0, a0, t0 = prev_pose
    x1, y1, a1, t1 = pose
    dt = t1 - t0
    if dt <= 0:
        return None
    da = (a1 - a0 + math.pi) % (2 * math.pi) - math.pi
    am = a0 + 0.5 * da                              # mid heading
    v = ((x1 - x0) * math.cos(am) + (y1 - y0) * math.sin(am)) / dt
    return v, da / dt
