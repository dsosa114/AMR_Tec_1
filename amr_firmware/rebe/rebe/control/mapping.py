"""
Physical commands (delta [rad], a [m/s^2]) <-> firmware percent commands.

All maps are LINEAR (coefficients PENDING calibration):
    steering  pct = c0 + k_left * delta  (delta >= 0)   |  c0 + k_right * delta  (delta < 0)
              firmware: 0 % = full left, 100 % = full right
    throttle  pct = t0 + kt * a + ktv * v               (a > a_db)
    coast     throttle 0, brake 0                       (a_coast <= a <= a_db)
    brake     pct = b0 + kb * (a_coast - a)             (a < a_coast), b0 = 40 % effective start
Throttle and brake are never non-zero together.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from ..config import MappingParams, VehicleParams


@dataclass
class ActuatorCommand:
    steer_pct: int
    brake_pct: int
    throttle_pct: int
    enable: int = 1
    reverse: int = 0
    # what the vehicle is expected to do with these percents (fed to the EKF)
    delta_eff: float = 0.0
    a_eff: float = 0.0
    zone: str = "coast"


class ActuatorMapper:
    def __init__(self, mapping: MappingParams, vehicle: VehicleParams):
        self.m = mapping
        self.veh = vehicle
        self._zone = "coast"
        self._i_err = 0.0

    # ------------------------------------------------------------ steering
    def steer_pct(self, delta: float) -> int:
        m = self.m
        d = float(np.clip(delta, self.veh.delta_min, self.veh.delta_max))
        k = m.steer_k_left if d >= 0 else m.steer_k_right
        return int(np.clip(round(m.steer_c0 + k * d), 0, 100))

    def steer_delta(self, pct: float) -> float:
        """Inverse map (for feedback and for the EKF's effective command)."""
        m = self.m
        x = float(pct) - m.steer_c0
        # left side (delta >= 0) has pct <= c0 because k_left < 0
        k = m.steer_k_left if x * np.sign(m.steer_k_left) >= 0 else m.steer_k_right
        return x / k if k != 0 else 0.0

    # ------------------------------------------------------------ longitudinal
    def _zone_of(self, a: float) -> str:
        m, ac = self.m, self.veh.a_coast
        h = m.a_hys
        z = self._zone
        if z == "throttle":
            return "throttle" if a > m.a_db - h else ("brake" if a < ac else "coast")
        if z == "brake":
            return "brake" if a < ac + h else ("throttle" if a > m.a_db else "coast")
        return "throttle" if a > m.a_db else ("brake" if a < ac else "coast")

    def longitudinal(self, a_cmd: float, v_hat: float, v_ref: float | None = None, dt: float = 0.1):
        m, ac = self.m, self.veh.a_coast
        self._zone = self._zone_of(a_cmd)
        if self._zone == "throttle":
            corr = 0.0
            if v_ref is not None and (m.pi_kp or m.pi_ki):
                err = v_ref - v_hat
                self._i_err = float(np.clip(self._i_err + err * dt, -5.0, 5.0))
                corr = m.pi_kp * err + m.pi_ki * self._i_err
            thr = m.throttle_t0 + m.throttle_kt * a_cmd + m.throttle_ktv * v_hat + corr
            return int(np.clip(round(thr), 0, m.throttle_max)), 0, float(a_cmd)
        self._i_err = 0.0
        if self._zone == "brake":
            brk = m.brake_b0 + m.brake_kb * (ac - a_cmd)
            return 0, int(np.clip(round(brk), 0, 100)), float(a_cmd)
        return 0, 0, float(ac)

    # ------------------------------------------------------------ full command
    def command(self, delta_cmd: float, a_cmd: float, v_hat: float, hold: bool = False,
                v_ref: float | None = None, dt: float = 0.1) -> ActuatorCommand:
        sp = self.steer_pct(delta_cmd)
        d_eff = self.steer_delta(sp)
        if hold:
            self._zone = "brake"
            return ActuatorCommand(sp, int(self.m.brake_hold), 0, 1, 0, d_eff,
                                   min(self.veh.a_comfort, 0.0) if v_hat > 0.05 else 0.0, "hold")
        thr, brk, a_eff = self.longitudinal(a_cmd, v_hat, v_ref, dt)
        return ActuatorCommand(sp, brk, thr, 1, 0, d_eff, a_eff, self._zone)

    def inverse(self, steer_pct: float, brake_pct: float, throttle_pct: float, v: float,
                enable: int = 1, emergency: int = 0):
        """
        Percent commands (e.g. what the RC driver sends on CAN) -> physical (delta, a),
        with the same linear maps used to command the car.
        """
        m, veh = self.m, self.veh
        delta = self.steer_delta(steer_pct)
        if emergency or not enable or brake_pct >= 100:
            a = veh.a_emergency if v > 0.05 else 0.0
        elif throttle_pct > m.throttle_t0:
            a = (throttle_pct - m.throttle_t0 - m.throttle_ktv * v) / m.throttle_kt
            a = max(a, veh.a_coast)
        elif brake_pct >= m.brake_b0:
            a = veh.a_coast - (brake_pct - m.brake_b0) / m.brake_kb
        else:
            a = veh.a_coast if v > 0.05 else 0.0
        return float(delta), float(a)

    @staticmethod
    def safe_stop(steer_pct: int = 55) -> ActuatorCommand:
        return ActuatorCommand(steer_pct, 100, 0, 0, 0, 0.0, 0.0, "safe_stop")
