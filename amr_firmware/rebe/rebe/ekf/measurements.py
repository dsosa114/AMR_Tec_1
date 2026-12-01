"""
Measurement models for the EKF.

Adding a sensor = writing one subclass of :class:`MeasurementModel` (or using
:class:`LinearMeasurement` with a constant H) and passing it to ``EKF.update``.
The EKF core never changes.

State order: x = [s, d, e_psi, v, delta, b_w]  (rebe.frenet.S, D, EPSI, V, DELTA, BW)
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np
from scipy.stats import chi2

from ..frenet import BW, D, DELTA, EPSI, NX, S, V, ReferencePath, StraightPath


@dataclass
class MeasurementContext:
    """Shared, slowly-changing information measurement models may need."""
    path: ReferencePath = field(default_factory=StraightPath)
    wheelbase: float = 1.35
    psi0: float = 0.0          # IMU heading of the maneuver frame's x axis [rad]


class MeasurementModel:
    """Base class. Subclasses set ``dim``, ``R`` and implement ``h`` and ``H``."""

    name: str = "measurement"
    dim: int = 1
    angle_idx: tuple = ()
    gate_prob: float | None = 0.99

    def __init__(self, R, name: str | None = None, gate_prob: float | None = 0.99):
        R = np.atleast_2d(np.asarray(R, float))
        if R.shape == (1, 1) and self.dim > 1:
            R = np.eye(self.dim) * R[0, 0]
        if R.ndim == 2 and R.shape[0] == 1 and R.shape[1] == self.dim and self.dim > 1:
            R = np.diag(R[0])
        self.R = R
        if name:
            self.name = name
        self.gate_prob = gate_prob
        self._gate = chi2.ppf(gate_prob, self.dim) if gate_prob else None

    @property
    def gate(self) -> float | None:
        return self._gate

    def h(self, x: np.ndarray, ctx: MeasurementContext) -> np.ndarray:
        raise NotImplementedError

    def H(self, x: np.ndarray, ctx: MeasurementContext) -> np.ndarray:
        raise NotImplementedError

    @staticmethod
    def std(*sigmas: float) -> np.ndarray:
        return np.diag(np.square(sigmas))


class LinearMeasurement(MeasurementModel):
    """z = H x + b  with a constant H. The quickest way to add a sensor."""

    def __init__(self, H, R, b=None, name: str = "linear", angle_idx=(), gate_prob=0.99):
        self._H = np.atleast_2d(np.asarray(H, float))
        assert self._H.shape[1] == NX, "H must have 6 columns"
        self.dim = self._H.shape[0]
        self.angle_idx = tuple(angle_idx)
        self._b = np.zeros(self.dim) if b is None else np.asarray(b, float)
        super().__init__(R, name=name, gate_prob=gate_prob)

    def h(self, x, ctx):
        return self._H @ x + self._b

    def H(self, x, ctx):
        return self._H


def _row(**entries) -> np.ndarray:
    r = np.zeros(NX)
    for k, v in entries.items():
        r[{"s": S, "d": D, "e_psi": EPSI, "v": V, "delta": DELTA, "b_w": BW}[k]] = v
    return r


# --------------------------------------------------------------------- catalogue
class EncoderSpeed(LinearMeasurement):
    """Encoder on the motor shaft, converted to rear-axle speed. z = v."""

    def __init__(self, sigma: float):
        super().__init__(_row(v=1.0)[None, :], [[sigma**2]], name="encoder")

    @staticmethod
    def counts_to_speed(delta_counts: float, dt: float, ppr: int,
                        wheel_radius: float, gear_ratio: float) -> float:
        rev_motor = delta_counts / ppr
        return 2.0 * np.pi * wheel_radius * rev_motor / gear_ratio / dt


class ZeroVelocity(LinearMeasurement):
    """ZUPT pseudo-measurement while stopped with the brake held. z = 0."""

    def __init__(self, sigma: float):
        super().__init__(_row(v=1.0)[None, :], [[sigma**2]], name="zupt", gate_prob=None)


class SteeringFeedback(LinearMeasurement):
    """Steering position feedback (CAN 0x101) converted to radians. z = delta."""

    def __init__(self, sigma: float):
        super().__init__(_row(delta=1.0)[None, :], [[sigma**2]], name="steering_fb")


class GyroYawRate(MeasurementModel):
    """BNO055 gyro z (rad/s, CCW positive). z = v tan(delta)/L + b_w."""
    name, dim = "gyro", 1

    def __init__(self, sigma: float):
        super().__init__([[sigma**2]])

    def h(self, x, ctx):
        return np.array([x[V] * np.tan(x[DELTA]) / ctx.wheelbase + x[BW]])

    def H(self, x, ctx):
        L = ctx.wheelbase
        return _row(v=np.tan(x[DELTA]) / L, delta=x[V] / (L * np.cos(x[DELTA]) ** 2), b_w=1.0)[None, :]


class ImuHeading(MeasurementModel):
    """
    BNO055 fused heading in IMUPLUS mode (no magnetometer), converted to
    radians, CCW positive (the BNO055 reports clockwise degrees: psi = -radians(h)).
    z = psi0 + psi_ref(s) + e_psi
    """
    name, dim, angle_idx = "imu_heading", 1, (0,)

    def __init__(self, sigma: float):
        super().__init__([[sigma**2]])

    def h(self, x, ctx):
        return np.array([ctx.psi0 + float(ctx.path.psi(x[S])) + x[EPSI]])

    def H(self, x, ctx):
        return _row(s=float(ctx.path.kappa(x[S])), e_psi=1.0)[None, :]


class LaneCenterMeasurement(MeasurementModel):
    """
    Vehicle pose relative to the cone-corridor centerline, from the fused
    camera + LiDAR lane fit (see rebe.perception.LaneEstimator).
        z = [lateral offset from centerline, heading relative to centerline]
        h = [d - d_c, e_psi - psi_c]
    The corridor centerline is the reference line (d_c = psi_c = 0) unless the
    course says otherwise (PENDING).
    """
    name, dim, angle_idx = "lane_center", 2, (1,)

    def __init__(self, sigma_d: float, sigma_psi: float, d_c: float = 0.0, psi_c: float = 0.0):
        super().__init__(self.std(sigma_d, sigma_psi))
        self.d_c, self.psi_c = d_c, psi_c

    def h(self, x, ctx):
        return np.array([x[D] - self.d_c, x[EPSI] - self.psi_c])

    def H(self, x, ctx):
        return np.vstack([_row(d=1.0), _row(e_psi=1.0)])


class BoundaryDistance(MeasurementModel):
    """
    Perpendicular distance to ONE cone line when only one side is visible.
    side = +1 (left boundary at d_b > d) or -1 (right boundary at d_b < d).
        z = side * (d_b - d)    (always positive)
    """
    name, dim = "boundary_distance", 1

    def __init__(self, sigma: float, d_b: float, side: int):
        super().__init__([[sigma**2]])
        self.d_b, self.side = d_b, int(np.sign(side))

    def h(self, x, ctx):
        return np.array([self.side * (self.d_b - x[D])])

    def H(self, x, ctx):
        return _row(d=-float(self.side))[None, :]


class VisualOdometry(MeasurementModel):
    """Camera odometry as body speed and yaw rate. z = [v, v tan(delta)/L]."""
    name, dim = "visual_odometry", 2

    def __init__(self, sigma_v: float, sigma_w: float):
        super().__init__(self.std(sigma_v, sigma_w))

    def h(self, x, ctx):
        return np.array([x[V], x[V] * np.tan(x[DELTA]) / ctx.wheelbase])

    def H(self, x, ctx):
        L = ctx.wheelbase
        return np.vstack([_row(v=1.0),
                          _row(v=np.tan(x[DELTA]) / L, delta=x[V] / (L * np.cos(x[DELTA]) ** 2))])
