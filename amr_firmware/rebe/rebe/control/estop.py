"""
Inference of the PHYSICAL emergency stop.

The AMR's two emergency buttons (one on each side) cut the traction motor's power.
Nothing tells the computer: the CAN nodes keep running, and the brake and the steering
still work. If the autonomous system kept commanding throttle while the motor has no
power, the MPC would see the car slowing down and ask for more and more throttle; when
the button is released the car would lurch forward.

So the stop is INFERRED from the motion, using the RAW speed measurements (encoder /
visual odometry), not the EKF (whose speed is pulled toward the commanded acceleration,
precisely the signal being checked):

  * stall:       throttle commanded (> t0 + margin) during ``stall_time`` while every
                 measured speed is below ``stall_speed``;
  * no traction: over the last ``window`` seconds the throttle was commanded the whole
                 time and asked for a mean acceleration a_exp >= accel_expected_min,
                 but the measured acceleration (least-squares slope of the raw speed)
                 is a_meas <= min(a_exp - deficit, 0): the car does not speed up although
                 the throttle should clearly make it.

Once detected the stop is LATCHED: throttle 0, brake held, until ``rearm()`` is called
by the operator (never automatically, so releasing the button cannot restart the car).
Thresholds are PENDING tuning on the real car (they depend on the throttle map).
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass

import numpy as np


@dataclass
class EstopParams:
    enabled: bool = True
    throttle_margin: float = 5.0      # [%] above the throttle dead-band t0
    stall_speed: float = 0.10         # [m/s]
    stall_time: float = 1.5           # [s]
    window: float = 1.5               # [s] window of the no-traction test
    accel_expected_min: float = 0.10  # [m/s^2] mean expected acceleration to judge
    deficit: float = 0.30             # [m/s^2] measured must be this far below expected


class PhysicalStopDetector:
    def __init__(self, params: EstopParams, throttle_t0: float, a_coast: float = -0.15):
        self.p = params
        self.t0_pct = throttle_t0
        self.a_coast = a_coast
        self.latched = False
        self.reason = ""
        self.t_latched = None
        self._speed = deque()          # (t, v_raw)
        self._cmd = deque()            # (t, throttle_pct, a_expected)
        self.a_meas = 0.0
        self.a_exp = 0.0

    def add_speed(self, t: float, v: float) -> None:
        """Raw speed measurement (encoder or visual odometry)."""
        self._speed.append((t, float(v)))
        self._trim(self._speed, t, max(self.p.window, self.p.stall_time) + 0.5)

    @staticmethod
    def _trim(q, t, span):
        while q and t - q[0][0] > span:
            q.popleft()

    def update(self, t: float, throttle_pct: float, a_expected: float) -> bool:
        """Every control step, with the throttle being commanded and what it should produce."""
        p = self.p
        self._cmd.append((t, float(throttle_pct), float(a_expected)))
        self._trim(self._cmd, t, max(p.window, p.stall_time) + 0.5)
        if not p.enabled or self.latched:
            return self.latched
        thr_on = p.throttle_margin + self.t0_pct

        def recent(q, span):
            return [x for x in q if t - x[0] <= span]

        # stall
        cmds = recent(self._cmd, p.stall_time)
        spd = recent(self._speed, p.stall_time)
        if (cmds and t - cmds[0][0] >= p.stall_time - 0.15 and all(c[1] > thr_on for c in cmds)
                and len(spd) >= 5 and max(s[1] for s in spd) < p.stall_speed):
            return self._latch(t, "throttle commanded but the car does not move")
        # no traction while moving
        cmds = recent(self._cmd, p.window)
        spd = recent(self._speed, p.window)
        if (cmds and t - cmds[0][0] >= p.window - 0.15 and all(c[1] > thr_on for c in cmds)
                and len(spd) >= 8 and spd[-1][0] - spd[0][0] >= 0.8 * p.window):
            tt = np.array([s[0] for s in spd]); vv = np.array([s[1] for s in spd])
            self.a_meas = float(np.polyfit(tt - tt[0], vv, 1)[0])
            self.a_exp = float(np.mean([c[2] for c in cmds]))
            if self.a_exp >= p.accel_expected_min and self.a_meas <= min(self.a_exp - p.deficit, 0.0):
                return self._latch(t, "throttle commanded but the car does not accelerate "
                                      f"(expected {self.a_exp:+.2f}, measured {self.a_meas:+.2f} m/s^2): "
                                      "motor without power?")
        return False

    def _latch(self, t, reason):
        self.latched, self.reason, self.t_latched = True, reason, t
        return True

    def rearm(self) -> None:
        """Operator confirms the emergency button is released and it is safe to continue."""
        self.latched, self.reason, self.t_latched = False, "", None
        self._cmd.clear()
