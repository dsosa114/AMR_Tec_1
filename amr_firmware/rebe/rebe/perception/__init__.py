"""
Module 3 — Perception: camera + LiDAR fusion of traffic cones, cone-corridor
(lane) estimation and the static object map. Sensor drivers and detectors are
out of scope (PENDING); this module starts from their outputs.
"""
from .escort import EscortFilter, EscortObservation, EscortStatus
from .fusion import ConeFusion, FusionParams
from .lane import LaneEstimator, LaneModel, LaneParams
from .lidar import cluster_scan
from .object_map import ObjectMap
from .zed import ZedParams, zed_objects_to_detections, zed_pose_to_odometry
from .types import (CONE, OBSTACLE, CameraDetection, FusedObject, LaneFit, LidarCluster,
                    LineFit, MapObject)

__all__ = [
    "EscortFilter", "EscortObservation", "EscortStatus",
    "ConeFusion", "FusionParams", "LaneEstimator", "LaneModel", "LaneParams",
    "cluster_scan", "ObjectMap", "CONE", "OBSTACLE", "CameraDetection", "FusedObject",
    "LaneFit", "LidarCluster", "LineFit", "MapObject", "ZedParams",
    "zed_objects_to_detections", "zed_pose_to_odometry",
]
