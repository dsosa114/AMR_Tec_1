#!/usr/bin/env python3
"""
Cloud alignment check v2: VLP-16 vs ZED 2i (AMR Tec 1, Task 3).

1. Collects N frames of both clouds in base_link (scene must be STILL).
2. Keeps LiDAR points inside the ZED view that HAVE a ZED neighbour (< 30 cm): points where the
   ZED has no data (texture-less floor/walls, out of range) are not misalignment and are ignored.
3. Reports the error by distance band (a rotation error grows with distance).
4. Runs ICP (ZED -> LiDAR) and prints the corrected zed_in_mount block for robot_geometry_1.yaml.

Usage (sensors_view running, use_description:=true):
    python3 cloud_alignment_check.py               # 15 frames, up to 6 m
    python3 cloud_alignment_check.py 20 2.5        # 20 frames, only points up to 2.5 m (busy room)

Busy areas: only frames where both clouds are < 50 ms apart are used, and LiDAR points that are not
in the same place in most frames (people walking) are dropped before comparing.
"""
import sys
import math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from scipy.spatial import cKDTree
import tf2_ros

TARGET = 'base_link'
MOUNT = 'sensor_mount_link'
CAM = 'zed2i_camera_link'
LIDAR_TOPIC = '/velodyne_points'
ZED_TOPIC = '/zed2i/zed_node/point_cloud/cloud_registered'
ZED_RANGE = [0.5, 6.0]
MAX_DT = 0.05           # s: max time between the LiDAR and ZED clouds of a pair
STATIC_TOL = 0.05       # m: a LiDAR point is static if it reappears within this in most frames
ZED_HFOV_DEG, ZED_VFOV_DEG = 100.0, 60.0
PAIR_MAX = 0.30          # m: farther than this = "ZED has no data there", ignored
GOOD = 0.05              # m


def tf_rt(t):
    q = t.transform.rotation
    x, y, z, w = q.x, q.y, q.z, q.w
    R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                  [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                  [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    p = t.transform.translation
    return R, np.array([p.x, p.y, p.z])


def rpy(R):
    return (math.atan2(R[2, 1], R[2, 2]), math.asin(max(-1.0, min(1.0, -R[2, 0]))),
            math.atan2(R[1, 0], R[0, 0]))


def to_xyz(msg):
    arr = point_cloud2.read_points(msg, field_names=('x', 'y', 'z'), skip_nans=True)
    if hasattr(arr, 'dtype') and arr.dtype.names:
        pts = np.stack([arr['x'], arr['y'], arr['z']], axis=-1).astype(np.float64)
    else:
        pts = np.array([tuple(p) for p in arr], dtype=np.float64).reshape(-1, 3)
    return pts[np.isfinite(pts).all(axis=1)]


def kabsch(A, B):
    """R, t minimising |R A + t - B|."""
    ca, cb = A.mean(0), B.mean(0)
    H = (A - ca).T @ (B - cb)
    U, _, Vt = np.linalg.svd(H)
    D = np.diag([1, 1, np.sign(np.linalg.det(Vt.T @ U.T))])
    R = Vt.T @ D @ U.T
    return R, cb - R @ ca


class Check(Node):
    def __init__(self, n):
        super().__init__('cloud_alignment_check')
        self.n = n
        self.buf = tf2_ros.Buffer()
        self.tl = tf2_ros.TransformListener(self.buf, self)
        self.lidar = None
        self.L = []
        self.Z = []
        self.Lr = []
        self.create_subscription(PointCloud2, LIDAR_TOPIC, self.on_lidar, qos_profile_sensor_data)
        self.create_subscription(PointCloud2, ZED_TOPIC, self.on_zed, qos_profile_sensor_data)
        print(f'Collecting {n} frames... keep the scene still.', flush=True)

    def on_lidar(self, msg):
        self.lidar = msg

    def on_zed(self, zmsg):
        if self.lidar is None:
            return

        def st(h):
            return h.stamp.sec + h.stamp.nanosec * 1e-9

        dt = abs(st(zmsg.header) - st(self.lidar.header))
        if dt > MAX_DT:
            self.get_logger().info(
                f'skip: clouds {1000*dt:.0f} ms apart', throttle_duration_sec=2.0)
            return
        try:
            Rl, pl = tf_rt(self.buf.lookup_transform(
                TARGET, self.lidar.header.frame_id, rclpy.time.Time()))
            Rz, pz = tf_rt(self.buf.lookup_transform(
                TARGET, zmsg.header.frame_id, rclpy.time.Time()))
            Rc, pc = tf_rt(self.buf.lookup_transform(
                zmsg.header.frame_id, TARGET, rclpy.time.Time()))
        except Exception as e:
            self.get_logger().warn(f'TF not ready: {e}', throttle_duration_sec=2.0)
            return
        L = to_xyz(self.lidar) @ Rl.T + pl
        Z = to_xyz(zmsg) @ Rz.T + pz
        Lc = L @ Rc.T + pc
        r = np.linalg.norm(Lc, axis=1)
        az = np.degrees(np.arctan2(Lc[:, 1], Lc[:, 0]))
        el = np.degrees(np.arctan2(Lc[:, 2], np.hypot(Lc[:, 0], Lc[:, 1])))
        m = (Lc[:, 0] > 0) & (r > ZED_RANGE[0]) & (r < ZED_RANGE[1]) & (
            abs(az) < ZED_HFOV_DEG / 2) & (abs(el) < ZED_VFOV_DEG / 2)
        if m.sum() < 50 or len(Z) == 0:
            self.get_logger().warn(
                'Too few LiDAR points in the ZED view', throttle_duration_sec=2.0)
            return
        self.L.append(L[m])
        self.Lr.append(r[m])
        self.Z.append(Z)
        print(f'  frame {len(self.L)}/{self.n}: {m.sum()} LiDAR pts in view, '
              f'{len(Z)} ZED pts', flush=True)
        if len(self.L) >= self.n:
            self.analyse()
            raise SystemExit

    def stats(self, L, r, tree, label):
        d, _ = tree.query(L)
        ok = d < PAIR_MAX
        dd, rr = d[ok], r[ok]
        print(f'\n--- {label} ---')
        print(f'LiDAR points with a ZED neighbour (<{100*PAIR_MAX:.0f} cm): {100*ok.mean():.1f} % '
              f'(the rest = no ZED data there, ignored)')
        print(f'Median {100*np.median(dd):.1f} cm | p90 {100*np.percentile(dd, 90):.1f} cm | '
              f'within {100*GOOD:.0f} cm: {100*np.mean(dd < GOOD):.1f} %')
        for a, b in [(0.5, 1.5), (1.5, 3.0), (3.0, 6.0)]:
            s = (rr >= a) & (rr < b)
            if s.sum() > 20:
                print(f'   {a:.1f}-{b:.1f} m: median {100*np.median(dd[s]):5.1f} cm  '
                      f'({s.sum()} pts)')
        return np.median(dd), np.mean(dd < GOOD)

    def analyse(self):
        # keep LiDAR points that reappear (within STATIC_TOL) in at least half of the other frames
        trees = [cKDTree(f) for f in self.L]
        keepL, keepR = [], []
        for i, (f, fr) in enumerate(zip(self.L, self.Lr)):
            hits = np.zeros(len(f))
            for j, t in enumerate(trees):
                if j != i:
                    hits += (t.query(f)[0] < STATIC_TOL)
            k = hits >= 0.5 * (len(self.L) - 1)
            keepL.append(f[k])
            keepR.append(fr[k])
        tot = sum(len(f) for f in self.L)
        kept = sum(len(f) for f in keepL)
        print(f'\nStatic filter: kept {kept}/{tot} LiDAR points ({100*kept/max(tot, 1):.0f} %); '
              'the rest moved (people) or were noise')
        L = np.vstack(keepL)
        r = np.concatenate(keepR)
        Z = np.vstack(self.Z)
        if len(Z) > 200000:
            Z = Z[np.random.default_rng(0).choice(len(Z), 200000, replace=False)]
        med0, good0 = self.stats(L, r, cKDTree(Z), 'BEFORE (current YAML)')

        # ICP: move the ZED cloud onto the LiDAR (point-to-point, shrinking pair distance)
        R_T, t_T = np.eye(3), np.zeros(3)
        for thr in [0.30] * 5 + [0.15] * 10 + [0.08] * 15:
            Zt = Z @ R_T.T + t_T
            d, idx = cKDTree(Zt).query(L)
            k = d < thr
            if k.sum() < 100:
                break
            dR, dt = kabsch(Zt[idx[k]], L[k])
            R_T, t_T = dR @ R_T, dR @ t_T + dt
        Zt = Z @ R_T.T + t_T
        med1, good1 = self.stats(L, r, cKDTree(Zt), 'AFTER ICP correction (preview)')

        ro, pi_, ya = (math.degrees(a) for a in rpy(R_T))
        print(f'\nCorrection found (applied to the ZED, in base_link): '
              f'x {100*t_T[0]:+.1f} y {100*t_T[1]:+.1f} z {100*t_T[2]:+.1f} cm | '
              f'roll {ro:+.2f} pitch {pi_:+.2f} yaw {ya:+.2f} deg')

        try:
            Rm, pm = tf_rt(self.buf.lookup_transform(TARGET, MOUNT, rclpy.time.Time()))
            Rcl, pcl = tf_rt(self.buf.lookup_transform(TARGET, CAM, rclpy.time.Time()))
        except Exception as e:
            print(f'Could not read {MOUNT}/{CAM} TF ({e}); is use_description:=true?')
            return
        Rc2, pc2 = R_T @ Rcl, R_T @ pcl + t_T  # corrected camera pose in base_link
        Rcm, pcm = Rm.T @ Rc2, Rm.T @ (pc2 - pm)                    # ... expressed in the mount
        r2 = rpy(Rcm)
        print('\nSuggested zed_in_mount (paste into robot_geometry_1.yaml):')
        print('zed_in_mount:')
        for k_, v in zip(['x', 'y', 'z'], pcm):
            print(f'  {k_}: {v:.4f}')
        for k_, v in zip(['roll', 'pitch', 'yaw'], r2):
            print(f'  {k_}: {v:.4f}')
        better = med1 < 0.8 * med0 or good1 > good0 + 0.1
        print('\nApply it only if AFTER is clearly better than BEFORE and the correction is small '
              '(< ~5 cm, < ~3 deg).' if better else
              '\nICP barely improves it: the current YAML is already as good '
              'as this scene allows.')


def main():
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 15
    if len(sys.argv) > 2:
        ZED_RANGE[1] = float(sys.argv[2])
    rclpy.init()
    node = Check(n)
    try:
        rclpy.spin(node)
    except (SystemExit, KeyboardInterrupt):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
