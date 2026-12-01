"""
Closed-loop simulator for testing the library without the car.

Truth is kept in a fixed WORLD Cartesian frame (rear axle, x along the cone
corridor, corridor centerline at y = 0), independently of the Frenet maneuver
frame, so the EKF / frame resets are really exercised.

Modeled imperfections: actuation delay, steering servo deadband + rate limit,
percent quantization, mismatched throttle/brake gains, sensor noise, gyro bias,
IMU heading offset, imperfect detection.
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass, field

import numpy as np

from ..config import MappingParams, Params, VehicleParams
from ..control.mapping import ActuatorCommand, ActuatorMapper
from ..perception import CONE, OBSTACLE, CameraDetection, LidarCluster


@dataclass
class WorldObject:
    x: float
    y: float
    radius: float
    kind: str = CONE
    t_on: float = -np.inf
    t_off: float = np.inf
    follow: tuple | None = None      # (x, y) body-frame offset: a person walking with the car

    def present(self, t: float) -> bool:
        return self.t_on <= t < self.t_off


@dataclass
class SimConfig:
    dt: float = 0.005
    deadband_pct: float = 4.0          # steering firmware TOLERANCIA_PCT
    servo_min_rate_frac: float = 0.3   # PWM 135/195 -> slowest moving speed fraction
    throttle_gain_err: float = 0.85    # true kt = nominal / this  (model mismatch)
    brake_gain_err: float = 1.1
    gyro_bias: float = 0.01
    heading_offset: float = 1.0
    enc_rate: float = 20.0
    imu_rate: float = 20.0
    perc_rate: float = 10.0
    p_detect_cam: float = 0.9
    p_detect_lidar: float = 0.95
    lidar_noise: float = 0.03
    cam_bearing_noise: float = 0.01
    cam_range: bool = True             # stereo depth available (ZED 2i)
    cam_range_rel: float = 0.03
    fov_range: float = 15.0
    fov_half_angle: float = 0.96       # ZED 2i
    lidar_fov_half_angle: float | None = None   # None = same as the camera; pi = 360 deg LiDAR
    lidar_range: float | None = None
    seed: int = 0
    estop_on: float = float("inf")     # physical emergency button pressed (motor power cut) ...
    estop_off: float = float("inf")    # ... and released [s]


class VehicleSim:
    def __init__(self, params: Params, objects: list[WorldObject], x0=(0.0, 0.0, 0.0),
                 cfg: SimConfig | None = None, true_vehicle: VehicleParams | None = None):
        self.cfg = cfg or SimConfig()
        self.veh = true_vehicle or params.vehicle
        self.map_nom = params.mapping
        self.mapper = ActuatorMapper(params.mapping, self.veh)
        self.noise = params.noise
        self.objects = objects
        self.rng = np.random.default_rng(self.cfg.seed)
        self.X, self.Y, self.psi = x0
        self.v, self.delta, self.a = 0.0, 0.0, 0.0
        self.t = 0.0
        self._queue: deque = deque()
        self._active = ActuatorMapper.safe_stop()
        self._next = {"enc": 0.0, "imu": 0.0, "perc": 0.0}
        self.history: list = []

    # ------------------------------------------------------------ actuation
    def apply(self, cmd: ActuatorCommand) -> None:
        self._queue.append((self.t + self.veh.actuation_delay, cmd))

    def _true_accel(self, c: ActuatorCommand) -> float:
        m, cfg = self.map_nom, self.cfg
        motor_off = cfg.estop_on <= self.t < cfg.estop_off      # brake still works, motor doesn't
        if motor_off and c.brake_pct < m.brake_b0:
            return self.veh.a_coast
        if not c.enable or c.brake_pct >= 100:
            a = self.veh.a_emergency
        elif c.throttle_pct > 0:
            a = (c.throttle_pct - m.throttle_t0 - m.throttle_ktv * self.v) / (m.throttle_kt / cfg.throttle_gain_err)
            a = max(a, self.veh.a_coast) if c.throttle_pct > m.throttle_t0 else self.veh.a_coast
        elif c.brake_pct >= m.brake_b0:
            a = self.veh.a_coast - (c.brake_pct - m.brake_b0) / (m.brake_kb / cfg.brake_gain_err)
        else:
            a = self.veh.a_coast
        return a

    def step(self, dt: float | None = None) -> None:
        dt = dt or self.cfg.dt
        while self._queue and self._queue[0][0] <= self.t:
            self._active = self._queue.popleft()[1]
        c = self._active
        # steering servo: P controller with deadband, PWM between min and max
        target = self.mapper.steer_delta(c.steer_pct)
        db = self.cfg.deadband_pct / abs(self.map_nom.steer_k_left)
        err = target - self.delta
        if abs(err) > db:
            rmax = self.veh.delta_rate_max
            rate = np.clip(abs(err) / self.veh.tau_delta, self.cfg.servo_min_rate_frac * rmax, rmax)
            self.delta += np.sign(err) * min(rate * dt, abs(err))
        self.delta = float(np.clip(self.delta, self.veh.delta_min, self.veh.delta_max))
        self.a = self._true_accel(c)
        L = self.veh.wheelbase
        self.X += self.v * np.cos(self.psi) * dt
        self.Y += self.v * np.sin(self.psi) * dt
        self.psi += self.v * np.tan(self.delta) / L * dt
        self.v = max(0.0, self.v + self.a * dt)
        self.t += dt

    @property
    def yaw_rate(self) -> float:
        return self.v * np.tan(self.delta) / self.veh.wheelbase

    # ------------------------------------------------------------ sensors
    def sensor_events(self) -> list[tuple]:
        """Measurements due at the current time: (kind, t, payload)."""
        cfg, n, ev = self.cfg, self.noise, []
        if self.t >= self._next["enc"]:
            self._next["enc"] += 1.0 / cfg.enc_rate
            ev.append(("encoder", self.t, self.v + self.rng.normal(0, n.encoder_v)))
        if self.t >= self._next["imu"]:
            self._next["imu"] += 1.0 / cfg.imu_rate
            ev.append(("gyro", self.t, self.yaw_rate + cfg.gyro_bias + self.rng.normal(0, n.gyro)))
            ev.append(("imu_heading", self.t, self.psi + cfg.heading_offset + self.rng.normal(0, n.imu_heading)))
        if self.t >= self._next["perc"]:
            self._next["perc"] += 1.0 / cfg.perc_rate
            ev.append(("perception", self.t, self._perception()))
        return ev

    def _perception(self):
        cfg = self.cfg
        cam, lid = [], []
        c, s = np.cos(self.psi), np.sin(self.psi)
        lid_fov = cfg.fov_half_angle if cfg.lidar_fov_half_angle is None else cfg.lidar_fov_half_angle
        lid_rng = cfg.fov_range if cfg.lidar_range is None else cfg.lidar_range
        for o in self.objects:
            if not o.present(self.t):
                continue
            if o.follow is not None:            # walks with the car (small wobble)
                xb = o.follow[0] + 0.1 * np.sin(0.7 * self.t)
                yb = o.follow[1] + 0.1 * np.sin(0.5 * self.t + 1.0)
            else:
                dx, dy = o.x - self.X, o.y - self.Y
                xb, yb = c * dx + s * dy, -s * dx + c * dy
            rng = np.hypot(xb, yb)
            ang = abs(np.arctan2(yb, xb))
            in_cam = xb > 0.3 and rng <= cfg.fov_range and ang <= cfg.fov_half_angle
            in_lid = rng <= lid_rng and ang <= lid_fov and rng > 0.3
            if not (in_cam or in_lid):
                continue
            if in_lid and self.rng.random() < cfg.p_detect_lidar:
                ext = 0.25 if o.kind == CONE else 2.0 * o.radius
                lid.append(LidarCluster(xb + self.rng.normal(0, cfg.lidar_noise),
                                        yb + self.rng.normal(0, cfg.lidar_noise), ext, 6, self.t))
            if in_cam and self.rng.random() < cfg.p_detect_cam:
                # ZED 2i: stereo depth with ~3 % error
                r_cam = rng * (1.0 + self.rng.normal(0, cfg.cam_range_rel)) if cfg.cam_range else None
                cam.append(CameraDetection(float(np.arctan2(yb, xb) + self.rng.normal(0, cfg.cam_bearing_noise)),
                                           o.kind, 0.85, r_cam, self.t))
        return cam, lid

    def record(self):
        self.history.append((self.t, self.X, self.Y, self.psi, self.v, self.delta, self.a))


# ---------------------------------------------------------------- scenarios
def cone_corridor(half_width: float = 3.5, x_from: float = -4.0, x_to: float = 80.0,
                  spacing: float = 3.0) -> list[WorldObject]:
    xs = np.arange(x_from, x_to + 1e-9, spacing)
    return ([WorldObject(float(x), half_width, 0.15, CONE) for x in xs]
            + [WorldObject(float(x), -half_width, 0.15, CONE) for x in xs])


def run(params: Params, objects: list[WorldObject], t_end: float, x0=(0.0, 0.0, 0.0),
        cfg: SimConfig | None = None, master_factory=None, on_step=None):
    """Run a closed-loop scenario. Returns (master, sim)."""
    from ..control import MasterController, SimInterface

    sim = VehicleSim(params, objects, x0, cfg)
    hw = SimInterface(sim)
    master = (master_factory or MasterController)(params, hw)
    dt_ctrl = 1.0 / params.rates.control
    next_ctrl = 0.0
    while sim.t < t_end:
        for kind, t, data in sim.sensor_events():
            if kind == "perception":
                master.on_perception(data[0], data[1], t)
            elif kind == "encoder":
                master.on_encoder(data, t)
            elif kind == "gyro":
                master.on_gyro(data, t)
            elif kind == "imu_heading":
                master.on_imu_heading(data, t)
        if sim.t >= next_ctrl:
            st = master.step(sim.t)
            next_ctrl += dt_ctrl
            sim.record()
            if on_step:
                on_step(master, sim, st)
        sim.step()
    return master, sim


def l_corner(direction: int = 1, entry_width: float = 7.0, exit_width: float = 6.0,
             x_wall: float = 30.0, spacing: float = 3.0, x_from: float = -4.0,
             exit_length: float = 25.0) -> list[WorldObject]:
    """
    L-shaped cone corner. Entry corridor along +x (centerline y = 0) ending at a wall
    of cones x = x_wall; exit corridor of width ``exit_width`` going +y (direction=+1,
    left) or -y (direction=-1, right), between x = x_wall - exit_width and x = x_wall.
    """
    sg = 1 if direction > 0 else -1
    h = 0.5 * entry_width
    xc = x_wall - exit_width                       # exit inner line / inner corner
    cones = []
    # outer entry line (reaches the wall)
    for x in np.arange(x_from, x_wall - 0.5 * spacing, spacing):
        cones.append((x, -sg * h))
    cones.append((x_wall, -sg * h))                # outer corner
    # inner entry line (ends at the inner corner)
    for x in np.arange(x_from, xc - 0.5 * spacing, spacing):
        cones.append((x, sg * h))
    cones.append((xc, sg * h))                     # inner corner
    # wall (becomes the exit's outer line) and the exit inner line
    for y in np.arange(-h + spacing, h + exit_length + 1e-9, spacing):
        cones.append((x_wall, sg * y))
    for y in np.arange(h + spacing, h + exit_length + 1e-9, spacing):
        cones.append((xc, sg * y))
    return [WorldObject(float(x), float(y), 0.15, CONE) for x, y in cones]


def t_junction(width: float = 7.0, exit_width: float = 6.0, x_wall: float = 30.0,
               spacing: float = 3.0, x_from: float = -4.0, arm: float = 20.0) -> list[WorldObject]:
    """Wall ahead, opening to BOTH sides (ambiguous: the car must stop)."""
    h, xc = 0.5 * width, x_wall - exit_width
    cones = []
    for sg in (1, -1):
        for x in np.arange(x_from, xc - 0.5 * spacing, spacing):
            cones.append((x, sg * h))
        cones.append((xc, sg * h))
        for y in np.arange(h + spacing, h + arm + 1e-9, spacing):
            cones.append((xc, sg * y))
    for y in np.arange(-h - arm, h + arm + 1e-9, spacing):
        cones.append((x_wall, y))
    return [WorldObject(float(x), float(y), 0.15, CONE) for x, y in cones]
