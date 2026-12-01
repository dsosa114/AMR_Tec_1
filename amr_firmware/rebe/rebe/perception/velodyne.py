"""
Velodyne VLP-16 (Puck) input without ROS.

Network (factory defaults, change them in the sensor's web page if needed):
    sensor IP 192.168.1.201, data packets UDP port 2368 (position packets: 8308)
    the host (Jetson A) must be in 192.168.1.x; one switch is fine.

Data packet (1206 bytes, single-return mode "Strongest" or "Last"):
    12 blocks x 100 bytes:  0xFFEE flag (bytes FF EE) | azimuth uint16 [0.01 deg] |
                            32 x (distance uint16 [2 mm], reflectivity uint8)
                            = two firing sequences of the 16 lasers
    4 bytes timestamp [us past the hour] | return mode byte | product id byte (0x22 = VLP-16)
Laser elevations (index 0..15): -15, 1, -13, 3, -11, 5, -9, 7, -7, 9, -5, 11, -3, 13, -1, 15 deg.
The second firing of a block has the azimuth interpolated halfway to the next block.

Coordinates follow the ROS velodyne driver: x forward (azimuth 0), y left, z up:
    x = d cos(w) cos(a),  y = -d cos(w) sin(a),  z = d sin(w)
VERIFY on the car: an object straight ahead must give x > 0, y ~ 0 and one on the left
y > 0; otherwise correct LIDAR_YAW (extrinsics).

Dual-return mode (return byte 0x39) is not supported here (use Strongest/Last).
"""
from __future__ import annotations

import math
import struct
from dataclasses import dataclass

import numpy as np

from ..config import VehicleParams
from ..frenet import Extrinsics
from .lidar import cluster_scan
from .types import LidarCluster

VLP16_ELEVATION_DEG = np.array([-15, 1, -13, 3, -11, 5, -9, 7, -7, 9, -5, 11, -3, 13, -1, 15], float)
PACKET_SIZE = 1206
_BLOCK = 100
_SIN_W = np.sin(np.radians(VLP16_ELEVATION_DEG))
_COS_W = np.cos(np.radians(VLP16_ELEVATION_DEG))


def decode_vlp16_packet(data: bytes):
    """Returns (x, y, z, azimuth_deg) arrays (valid returns only) for one data packet."""
    if len(data) != PACKET_SIZE:
        return None
    raw = np.frombuffer(data[:1200], dtype=np.uint8).reshape(12, _BLOCK)
    flags = raw[:, 0].astype(np.uint16) | (raw[:, 1].astype(np.uint16) << 8)
    if not np.all(flags == 0xEEFF):
        return None
    az = (raw[:, 2].astype(np.uint16) | (raw[:, 3].astype(np.uint16) << 8)).astype(float) / 100.0
    # interpolated azimuth of the second firing in each block
    nxt = np.roll(az, -1)
    nxt[-1] = az[-1] + (az[-1] - az[-2])
    gap = (nxt - az) % 360.0
    az2 = (az + 0.5 * gap) % 360.0
    ch = raw[:, 4:].reshape(12, 32, 3)
    dist = (ch[:, :, 0].astype(np.uint16) | (ch[:, :, 1].astype(np.uint16) << 8)).astype(float) * 0.002
    azi = np.concatenate([np.repeat(az[:, None], 16, 1), np.repeat(az2[:, None], 16, 1)], axis=1)
    laser = np.tile(np.arange(16), 2)[None, :].repeat(12, 0)
    ok = dist > 0.0
    d, a, l = dist[ok], np.radians(azi[ok]), laser[ok]
    x = d * _COS_W[l] * np.cos(a)
    y = -d * _COS_W[l] * np.sin(a)
    z = d * _SIN_W[l]
    return x, y, z, np.degrees(a)


class Vlp16Assembler:
    """Accumulates packets and returns a full 360 deg rotation when the azimuth wraps."""

    def __init__(self):
        self._pts = []
        self._last_az = None

    def add(self, data: bytes):
        dec = decode_vlp16_packet(data)
        if dec is None:
            return None
        x, y, z, az = dec
        out = None
        first = float(az[0]) if az.size else None
        if first is not None and self._last_az is not None and first < self._last_az - 180.0:
            out = np.column_stack([np.concatenate(p) for p in zip(*self._pts)]) if self._pts else None
            self._pts = []
        self._pts.append((x, y, z))
        if az.size:
            self._last_az = float(az[-1])
        return out


@dataclass
class CloudFilter:
    """Turns a 3D cloud (LiDAR frame) into 2D obstacle clusters (LiDAR frame)."""
    lidar_height: float = 1.20       # LiDAR origin above the ground [m]        PENDING
    z_min_ground: float = 0.10       # keep points from this height above ground (drops the ground)
    z_max_ground: float = 1.80       # ... up to this height (cones, people, boxes)
    max_range: float = 20.0
    self_margin: float = 0.15        # drop points inside the vehicle box + margin (own body)
    grid: float = 0.05               # 2D grid to thin the slice [m]
    break_dist: float = 0.30         # cluster breakpoint [m]

    def clusters(self, xyz: np.ndarray, extr: Extrinsics, vehicle: VehicleParams,
                 t: float = 0.0) -> list[LidarCluster]:
        if xyz is None or len(xyz) == 0:
            return []
        x, y, z = xyz[:, 0], xyz[:, 1], xyz[:, 2]
        zg = z + self.lidar_height
        keep = (zg >= self.z_min_ground) & (zg <= self.z_max_ground) & (np.hypot(x, y) <= self.max_range)
        x, y = x[keep], y[keep]
        # own body: vehicle box in the body frame
        b = extr.to_body(np.column_stack([x, y])) if len(x) else np.zeros((0, 2))
        m = self.self_margin
        inside = ((b[:, 0] > -vehicle.l_rear - m) & (b[:, 0] < vehicle.l_front + m) &
                  (np.abs(b[:, 1]) < 0.5 * vehicle.width + m)) if len(b) else np.zeros(0, bool)
        x, y = x[~inside], y[~inside]
        if not len(x):
            return []
        xy = np.unique(np.round(np.column_stack([x, y]) / self.grid) * self.grid, axis=0)
        return cluster_scan(np.hypot(xy[:, 0], xy[:, 1]), np.arctan2(xy[:, 1], xy[:, 0]), t,
                            max_range=self.max_range, break_dist=self.break_dist)


def pointcloud2_to_xyz(msg) -> np.ndarray:
    """sensor_msgs/PointCloud2 (float32 x, y, z fields) -> (N, 3), without per-point Python loops."""
    off = {f.name: f.offset for f in msg.fields}
    dt = np.dtype({"names": ["x", "y", "z"], "formats": ["<f4"] * 3,
                   "offsets": [off["x"], off["y"], off["z"]], "itemsize": msg.point_step})
    arr = np.frombuffer(bytes(msg.data), dtype=dt, count=msg.width * msg.height)
    xyz = np.column_stack([arr["x"], arr["y"], arr["z"]]).astype(float)
    return xyz[np.all(np.isfinite(xyz), axis=1)]


def encode_vlp16_packet(points_by_firing, azimuths_deg) -> bytes:
    """
    Test helper (inverse of the decoder): 12 blocks; ``points_by_firing[b]`` is a list of
    32 distances [m] (two firings x 16 lasers) for block b at azimuth ``azimuths_deg[b]``.
    """
    out = bytearray()
    for b in range(12):
        out += b"\xff\xee" + struct.pack("<H", int(round(azimuths_deg[b] * 100)) % 36000)
        for dist in points_by_firing[b]:
            out += struct.pack("<HB", int(round(dist / 0.002)), 100)
    out += struct.pack("<I", 0) + bytes([0x37, 0x22])
    return bytes(out)
