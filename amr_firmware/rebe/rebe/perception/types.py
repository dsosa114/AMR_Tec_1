"""Data types exchanged by the perception module. Sensor drivers are out of scope."""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import Optional

import numpy as np

CONE = "cone"
OBSTACLE = "obstacle"


@dataclass
class CameraDetection:
    """
    One detection from the camera detector (model PENDING, e.g. a YOLO cone
    detector). Expressed in the CAMERA frame (x forward, y left).
    """
    bearing: float                 # [rad], CCW positive
    label: str = CONE              # "cone" | "obstacle" | ...
    confidence: float = 0.8
    range: Optional[float] = None  # monocular/stereo range estimate if available [m]
    t: float = 0.0


@dataclass
class LidarCluster:
    """A cluster of LiDAR returns in the LIDAR frame."""
    x: float
    y: float
    extent: float                  # largest point-to-point distance [m]
    n_points: int
    t: float = 0.0


@dataclass
class FusedObject:
    """Camera + LiDAR fused object in the BODY frame (rear axle)."""
    x: float
    y: float
    kind: str
    radius: float
    confidence: float
    sigma: float                   # position std [m]
    sources: tuple = ()
    t: float = 0.0


@dataclass
class MapObject:
    """Static object; (x, y) local maneuver-frame coordinates, (s, d) derived on the current path."""
    id: int
    s: float
    d: float
    radius: float
    kind: str
    confidence: float
    n_obs: int = 1
    first_seen: float = 0.0
    last_seen: float = 0.0
    is_boundary: bool = False      # set by the lane model for cones on a boundary line
    weight: float = 1.0            # accumulated inverse-variance weight
    x: float = 0.0                 # local Cartesian position in the maneuver frame (primary)
    y: float = 0.0


@dataclass
class LineFit:
    """y = c0 + c1 x (body frame) or d = c0 + c1 s (Frenet frame)."""
    c0: float
    c1: float
    n: int
    rms: float

    def __call__(self, x):
        return self.c0 + self.c1 * np.asarray(x, float)


@dataclass
class LaneFit:
    """Cone-corridor fit in the BODY frame, used to build the EKF lane measurement."""
    left: Optional[LineFit] = None
    right: Optional[LineFit] = None
    width: Optional[float] = None
    center_offset: Optional[float] = None    # vehicle lateral offset from centerline [m], left +
    center_heading: Optional[float] = None   # vehicle heading relative to centerline [rad]
    inlier_ids: list = field(default_factory=list)
    t: float = 0.0

    @property
    def valid(self) -> bool:
        return self.center_offset is not None
