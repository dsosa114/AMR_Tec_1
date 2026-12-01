"""
Camera + LiDAR fusion into cones / obstacles in the body frame (preliminary).

Rule set:
  * camera detection <-> LiDAR cluster associated by bearing (as seen from the
    camera) within ``bearing_gate`` and, if the camera gives a range, within
    ``range_gate``; greedy, best match first.
  * matched      -> LiDAR position, camera label, confidence 1-(1-pc)(1-pl)
  * LiDAR only   -> cone if its extent fits a cone, otherwise obstacle
  * camera only  -> kept only if it carries a range; with the ZED 2i every detection
                    has stereo depth, sigma = max(5 cm, 3 % of range)
Time alignment / motion compensation between the sensors: PENDING.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from ..frenet import Extrinsics
from .types import CONE, OBSTACLE, CameraDetection, FusedObject, LidarCluster


@dataclass
class FusionParams:
    bearing_gate: float = 0.05        # [rad]                 PENDING
    range_gate: float = 1.0           # [m]                   PENDING
    max_dt: float = 0.1               # max camera/LiDAR time difference [s]
    cone_radius: float = 0.15         # [m] traffic cone base radius   PENDING
    cone_extent: tuple = (0.05, 0.5)  # LiDAR extent accepted as a cone [m]
    obstacle_min_radius: float = 0.2  # [m]
    lidar_conf: float = 0.6
    sigma_lidar: float = 0.05         # [m]
    sigma_camera_range: float = 0.5   # [m] fallback when the range is not from stereo
    # ZED 2i stereo depth error grows with range: sigma = max(min, rel * r)    PENDING
    camera_range_rel: float = 0.03
    camera_range_min_sigma: float = 0.05
    camera_only_scale: float = 0.5    # confidence factor for single-sensor objects
    lidar_only_scale: float = 0.7


class ConeFusion:
    def __init__(self, params: FusionParams | None = None,
                 camera_extrinsics: Extrinsics | None = None,
                 lidar_extrinsics: Extrinsics | None = None):
        self.p = params or FusionParams()
        self.cam = camera_extrinsics or Extrinsics()
        self.lid = lidar_extrinsics or Extrinsics()

    def camera_sigma(self, rng: float | None) -> float:
        p = self.p
        if rng is None:
            return p.sigma_camera_range
        return max(p.camera_range_min_sigma, p.camera_range_rel * float(rng))

    def _lidar_object(self, cl: LidarCluster, xb: float, yb: float, conf: float,
                      label: str | None, sources: tuple) -> FusedObject:
        p = self.p
        lo, hi = p.cone_extent
        if label is None:
            label = CONE if lo <= cl.extent <= hi else OBSTACLE
        radius = p.cone_radius if label == CONE else max(0.5 * cl.extent, p.obstacle_min_radius)
        return FusedObject(xb, yb, label, radius, conf, p.sigma_lidar, sources, cl.t)

    def fuse(self, camera: list[CameraDetection], lidar: list[LidarCluster]) -> list[FusedObject]:
        p = self.p
        # LiDAR clusters -> body frame, then bearing/range as seen from the camera
        lb = self.lid.to_body(np.array([[c.x, c.y] for c in lidar])) if lidar else np.zeros((0, 2))
        rel = lb - np.array([self.cam.x, self.cam.y])
        cam_bearing = np.arctan2(rel[:, 1], rel[:, 0]) - self.cam.yaw if len(lb) else np.zeros(0)
        cam_range = np.linalg.norm(rel, axis=1) if len(lb) else np.zeros(0)

        pairs = []
        for i, det in enumerate(camera):
            for j, cl in enumerate(lidar):
                if abs(det.t - cl.t) > p.max_dt:
                    continue
                db = abs((det.bearing - cam_bearing[j] + np.pi) % (2 * np.pi) - np.pi)
                if db > p.bearing_gate:
                    continue
                if det.range is not None and abs(det.range - cam_range[j]) > max(
                        p.range_gate, 3.0 * self.camera_sigma(det.range)):
                    continue
                pairs.append((db, i, j))
        pairs.sort()
        used_c, used_l, out = set(), set(), []
        for _, i, j in pairs:
            if i in used_c or j in used_l:
                continue
            used_c.add(i); used_l.add(j)
            det = camera[i]
            conf = 1.0 - (1.0 - det.confidence) * (1.0 - p.lidar_conf)
            out.append(self._lidar_object(lidar[j], lb[j, 0], lb[j, 1], conf, det.label,
                                          ("camera", "lidar")))
        for j, cl in enumerate(lidar):
            if j not in used_l:
                out.append(self._lidar_object(cl, lb[j, 0], lb[j, 1],
                                              p.lidar_conf * p.lidar_only_scale, None, ("lidar",)))
        for i, det in enumerate(camera):
            if i in used_c or det.range is None:
                continue
            b = det.bearing + self.cam.yaw
            xb = self.cam.x + det.range * np.cos(b)
            yb = self.cam.y + det.range * np.sin(b)
            r = p.cone_radius if det.label == CONE else p.obstacle_min_radius
            out.append(FusedObject(xb, yb, det.label, r, det.confidence * p.camera_only_scale,
                                   self.camera_sigma(det.range), ("camera",), det.t))
        return out
