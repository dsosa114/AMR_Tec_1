"""Module 1 — EKF (state estimation in the Frenet frame)."""
from .core import EKF, UpdateResult
from .measurements import (
    BoundaryDistance, EncoderSpeed, GyroYawRate, ImuHeading, LaneCenterMeasurement,
    LinearMeasurement, MeasurementContext, MeasurementModel, SteeringFeedback,
    VisualOdometry, ZeroVelocity,
)
from ..config import Params


def default_sensor_models(params: Params) -> dict:
    """The sensor catalogue of the spec, configured from params.noise."""
    n = params.noise
    return {
        "encoder": EncoderSpeed(n.encoder_v),
        "gyro": GyroYawRate(n.gyro),
        "imu_heading": ImuHeading(n.imu_heading),
        "lane_center": LaneCenterMeasurement(n.camera_d, n.camera_psi),
        "visual_odometry": VisualOdometry(n.vo_v, n.vo_w),
        "steering_fb": SteeringFeedback(n.steering_fb),
        "zupt": ZeroVelocity(n.zupt),
    }


__all__ = [
    "EKF", "UpdateResult", "MeasurementModel", "LinearMeasurement", "MeasurementContext",
    "EncoderSpeed", "GyroYawRate", "ImuHeading", "LaneCenterMeasurement",
    "BoundaryDistance", "VisualOdometry", "SteeringFeedback", "ZeroVelocity",
    "default_sensor_models",
]
