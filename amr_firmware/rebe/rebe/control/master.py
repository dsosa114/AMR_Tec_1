"""
Module 6 — Master Controller: owns and schedules all modules and talks to the
car through a HardwareInterface.

Sensor drivers (out of scope) push data in with the ``on_*`` methods, each with
its own timestamp. ``step(t)`` runs at the control rate:

    EKF predict -> (planner + behavior at planner rate, frame reset on new
    maneuver) -> delay-compensated MPC -> actuator mapping -> hardware

Fase 1 (sin CAN):
    1.2  each step reads ``hw.read_feedback()``; every new measured steering
         percent from the Interpreter goes to ``on_steering_feedback``.
    1.6  ``self.heartbeat`` (HeartbeatMonitor fed by the thread that receives
         Jetson B's perception on UDP 5005, or HeartbeatReceiver) — if B's packets
         stop for more than its timeout, perception is stale: the car brakes like
         tracking_lost and stays latched until ``rearm()``. None = disabled.
"""
from __future__ import annotations

from dataclasses import dataclass, field

import numpy as np

from ..config import Params
from ..ekf import EKF, MeasurementModel, default_sensor_models
from ..frenet import D, DELTA, EPSI, S, V, ReferencePath, StraightPath, vehicle_local_pose
from ..mpc import MPCController
from ..frenet import body_to_local
from ..perception import (CONE, CameraDetection, ConeFusion, EscortFilter, LaneEstimator,
                          LaneModel, LidarCluster, ObjectMap)
from ..planning import BehaviorFSM, CornerContext, Plan, State, WorldView
from .estop import EstopParams, PhysicalStopDetector
from .hardware import HardwareInterface
from .mapping import ActuatorCommand, ActuatorMapper


@dataclass
class MasterStatus:
    t: float
    state: str
    x: np.ndarray
    std: np.ndarray
    u: np.ndarray
    cmd: ActuatorCommand | None
    mpc_status: str = ""
    mpc_ms: float = 0.0
    d_f: float | None = None
    emergency: bool = False
    info: dict = field(default_factory=dict)


class MasterController:
    def __init__(self, params: Params, hardware: HardwareInterface,
                 path: ReferencePath | None = None, fusion: ConeFusion | None = None,
                 require_lane_fit: bool = True):
        self.p = params
        self.hw = hardware
        self.ekf = EKF(params, path or StraightPath())
        self.sensors: dict[str, MeasurementModel] = default_sensor_models(params)
        self.fusion = fusion or ConeFusion()
        self.lane_est = LaneEstimator()
        self.lane_model = LaneModel()
        self.objects = ObjectMap(params.perception)
        self.escort = EscortFilter(params.escort, params.vehicle)
        self._transient: list = []            # (x_local, y_local, t) persons too close right now
        self.behavior = BehaviorFSM(params.planner, params.vehicle, turn=params.turn)
        self.mpc = MPCController(params.mpc, params.vehicle)
        self.mapper = ActuatorMapper(params.mapping, params.vehicle)
        self.estop = PhysicalStopDetector(EstopParams(), params.mapping.throttle_t0, params.vehicle.a_coast)

        self.require_lane_fit = require_lane_fit
        self.zupt_on_hold = True              # shadow mode: False (the human may be driving)
        self.aligned = not require_lane_fit
        self._psi0_set = False
        self._psi0_samples: list[float] = []
        self.heading_init_samples = 20           # ~1 s of BNO055 data at 20 Hz
        self.u = np.zeros(2)                  # last MPC command (physical)
        self.plan: Plan | None = None
        self.state = State.CRUISE
        self._hold = True
        self._emergency = False
        self._lost = False
        self._k = 0
        self._plan_every = max(1, int(round(params.rates.control / params.rates.planner)))
        self.last_lane_fit = None
        self._corridor = self.lane_model.corridor
        self.log: list[MasterStatus] = []
        self.events: list[tuple] = []
        # 1.2 measured steering from the hardware (no-op with SimInterface)
        self.use_steering_fb = True
        self._fb_last_key = None
        self._fb_gated_since: float | None = None     # EKF chi^2 gate rejecting steering_fb
        self._fb_gated_reported = False
        self.fb_gated_warn_s = 0.5
        # 1.6 perception heartbeat from Jetson B: object with .stale() and .age()
        self.heartbeat = None
        self._perception_stale = False

    @property
    def path(self) -> ReferencePath:
        return self.ekf.path

    # ================================================================ sensor inputs
    def on_measurement(self, name_or_model, z, t: float):
        m = self.sensors[name_or_model] if isinstance(name_or_model, str) else name_or_model
        return self.ekf.update(m, z, t)

    def on_encoder(self, v: float, t: float):
        self.estop.add_speed(t, v)              # raw speed for the physical-stop inference
        return self.on_measurement("encoder", v, t)

    def on_gyro(self, w: float, t: float):
        return self.on_measurement("gyro", w, t)

    def on_imu_heading(self, psi: float, t: float):
        """psi in rad, CCW positive (convert the BNO055 clockwise heading first)."""
        if not self._psi0_set:
            # The heading origin is only known once the corridor fit has aligned e_psi.
            # It is the circular mean of the first ``heading_init_samples`` readings:
            # a single noisy sample would leave a permanent bias in e_psi.
            if not self.aligned:
                return None
            self._psi0_samples.append(psi - self.ekf.x[EPSI] - self.path.psi(self.ekf.x[S]))
            if len(self._psi0_samples) >= self.heading_init_samples:
                a = np.asarray(self._psi0_samples)
                self.ekf.ctx.psi0 = float(np.arctan2(np.sin(a).mean(), np.cos(a).mean()))
                self._psi0_set = True
                self.events.append((t, "psi0", self.ekf.ctx.psi0))
            return None
        return self.on_measurement("imu_heading", psi, t)

    def on_visual_odometry(self, v: float, w: float, t: float):
        self.estop.add_speed(t, v)
        return self.on_measurement("visual_odometry", [v, w], t)

    def on_steering_feedback(self, pct: float, t: float):
        return self.on_measurement("steering_fb", self.mapper.steer_delta(pct), t)

    def _ingest_hw_feedback(self, t: float) -> None:
        """1.2: feed the newest measured steering percent (if any) to the EKF."""
        if not self.use_steering_fb:
            return
        try:
            fb = self.hw.read_feedback()
        except Exception:
            return
        if not fb:
            return
        pct, key = fb.get("steer_meas_pct"), fb.get("t_feather_ms")
        if pct is None or key is None or key == self._fb_last_key:
            return
        self._fb_last_key = key
        edad = (((fb.get("raw") or {}).get("fb") or {}).get("dir") or {}).get("edad", 0) or 0
        lag = float(fb.get("age_s") or 0.0) + max(float(edad), 0.0) / 1000.0
        # measurement time, never before the EKF's current time nor after t
        t_meas = min(t, max(float(self.ekf.t), t - lag))
        r = self.on_steering_feedback(float(pct), t_meas)
        # The EKF gate rejects a measured steering far from its own delta (~0.14 rad
        # with default noise). Large mismatches are servo faults that LinkMonitor
        # (1.5) already latches; here we only make sustained rejection visible.
        if r is not None and not getattr(r, "accepted", True):
            if self._fb_gated_since is None:
                self._fb_gated_since = t
            if not self._fb_gated_reported and t - self._fb_gated_since >= self.fb_gated_warn_s:
                self.events.append((t, "steering_fb_gated", float(r.innovation[0]), float(r.nis)))
                self._fb_gated_reported = True
        else:
            self._fb_gated_since = None
            self._fb_gated_reported = False

    def on_perception(self, camera: list[CameraDetection], lidar: list[LidarCluster], t: float,
                      ekf_update: bool = True):
        """
        Fused camera + LiDAR frame: lane measurement for the EKF + object map + corridor.
        ``ekf_update=False`` uses the frame only for the map/corridor (e.g. virtual cones).
        """
        self.ekf.predict_to(t)
        fused = self.fusion.fuse(camera, lidar)
        # person walking beside the car (emergency buttons): not a static obstacle
        turn_dir = self.behavior.turn.direction if self.turning else 0
        fused, _escorts, transient = self.escort.split(fused, t, turn_dir, self._is_mapped)
        if transient:
            loc = body_to_local(np.array([[e.x, e.y] for e in transient]), self.ekf.x, self.path)
            self._transient = [(float(x), float(y), t) for x, y in loc]
        if self.turning:
            # the straight-corridor lane fit is not valid around an L corner: map only
            self.objects.update(fused, t, self.ekf.x, self.path)
            return None
        fit = self.lane_est.fit(fused, t)
        self.last_lane_fit = fit
        if fit.valid:
            z = np.array([fit.center_offset, fit.center_heading])
            if not self.aligned:
                # first corridor fit defines the reference line (corridor centerline)
                self.ekf.x[D], self.ekf.x[EPSI] = z
                self.ekf.P[D, D] = self.p.noise.camera_d ** 2
                self.ekf.P[EPSI, EPSI] = self.p.noise.camera_psi ** 2
                self.aligned = True
                self.events.append((t, "aligned", z.copy()))
            elif ekf_update:
                self.ekf.update(self.sensors["lane_center"], z, t)
        self.objects.update(fused, t, self.ekf.x, self.path)
        self.lane_model.update(self.objects.confirmed(), float(self.ekf.x[S]))
        return fit

    def _is_mapped(self, o) -> bool:
        """Detection (body frame) coincides with a confirmed static map object."""
        if not self.objects.objects:
            return False
        x, y = body_to_local(np.array([[o.x, o.y]]), self.ekf.x, self.path)[0]
        gate = self.p.perception.assoc_gate
        return any(np.hypot(m.x - x, m.y - y) < gate for m in self.objects.confirmed())

    # ================================================================ planning
    @property
    def turning(self) -> bool:
        return self.behavior.turn is not None

    def corner_context(self) -> CornerContext:
        x, y, _, objs = self.objects.local_arrays(kinds=(CONE,))
        pose = vehicle_local_pose(self.ekf.x, self.path)
        if self.turning:
            yc, w = self.behavior.turn.entry_y_center, self.behavior.turn.entry_width
        else:
            s = float(self.ekf.x[S])
            lo, hi = self.lane_model.corridor(np.array([s]))
            m = self.lane_model.p.corridor_margin
            yc, w = 0.5 * float(lo[0] + hi[0]), float(hi[0] - lo[0]) + 2 * m
        pp = self.p.perception
        return CornerContext(np.column_stack([x, y]) if len(x) else np.zeros((0, 2)),
                             [o.id for o in objs], pose, yc, w, pp.fov_range, pp.fov_half_angle)

    def world_view(self) -> WorldView:
        s, d, r, objs = self.objects.arrays()
        ox = np.array([o.x for o in objs]); oy = np.array([o.y for o in objs])
        pl = self.p.planner
        rsafe = np.array([pl.r_safe_cone if o.kind == CONE else pl.r_safe for o in objs])
        ids = [o.id for o in objs]
        # persons in the escort band that are too close for the current maneuver:
        # obstacles for this tick only (never mapped)
        hold = self.p.escort.hold_time
        tr = [p_ for p_ in self._transient if self.ekf.t - p_[2] <= hold]
        self._transient = tr
        if tr:
            tx = np.array([p_[0] for p_ in tr]); ty = np.array([p_[1] for p_ in tr])
            if isinstance(self.path, StraightPath):
                ts_, td_ = tx, ty
            else:
                ts_, td_ = self.path.from_local(tx, ty, s_guess=tx)
            s, d = np.concatenate([s, np.atleast_1d(ts_)]), np.concatenate([d, np.atleast_1d(td_)])
            ox, oy = np.concatenate([ox, tx]), np.concatenate([oy, ty])
            r = np.concatenate([r, np.full(len(tr), self.p.escort.person_radius)])
            rsafe = np.concatenate([rsafe, np.full(len(tr), pl.r_safe)])
            ids = ids + [f"person{i}" for i in range(len(tr))]
        inflate = pl.k_sigma * float(np.sqrt(max(self.ekf.P[D, D], 0.0)))
        bclear = self.fusion.p.cone_radius + pl.r_safe_cone
        return WorldView(s, d, r, rsafe, ids, self._corridor, inflate, bclear, ox, oy,
                         self.escort.constraints())

    def _reset_with_path(self, s0: float, d0: float, new_path: ReferencePath, lane_width):
        """Frame reset (s = 0) onto a new reference path: rigid transform of the map."""
        xo, yo, po = self.path.to_local(s0, d0)
        self.ekf.reset_frame(s0=s0, d0=d0, new_path=new_path)
        self.objects.transform(float(xo), float(yo), float(po))
        self.objects.refresh(new_path)
        if lane_width is not None:
            self.lane_model = LaneModel(self.lane_model.p)
            self.lane_model.width = lane_width
            self.lane_model.s_min = -0.5      # ignore the corridor we came from
            self.lane_est.width = lane_width
            self.lane_est._center_prev = None

    def _plan(self, t: float):
        ctx = self.corner_context()
        out = self.behavior.step(t, self.ekf.x, self.path, self.world_view(), self.p.planner.d_pref, ctx)
        if out.reset is not None:
            s0, d0, new_path = out.reset
            self._reset_with_path(s0, d0, new_path, out.lane_reset_width)
            self.events.append((t, "maneuver", out.state.value, out.plan.d_f))
            if self.behavior.turn is not None:
                c = self.behavior.turn.cand
                self.events.append((t, "turn_start", self.behavior.turn.direction, round(c.radius, 2),
                                    round(c.l_in, 2), round(self.behavior.turn.exit_width, 2)))
            else:
                self.events.append((t, "turn_end"))
        elif out.new_maneuver:
            shift = self.ekf.reset_frame(s0=out.plan.s_start)
            self.objects.shift(shift.s0, shift.d0)
            self.lane_model.shift(shift.s0, shift.d0)
            self.behavior.apply_shift(shift)
            self.events.append((t, "maneuver", out.state.value, out.plan.d_f))
        if out.path_update is not None:
            self.ekf.ctx.path = out.path_update
            self.objects.refresh(out.path_update)
        self._corridor = out.corridor_fn if out.corridor_fn is not None else self.lane_model.corridor
        self.plan = self.behavior.plan
        if out.state != self.state:
            self.events.append((t, "state", self.state.value, out.state.value))
        self.state = out.state
        self._hold = out.hold_brake
        self._emergency = out.emergency
        return out

    # ================================================================ control step
    def step(self, t: float) -> MasterStatus:
        self._ingest_hw_feedback(t)
        self.ekf.predict_to(t)
        v_hat = float(self.ekf.x[V])
        info = {}
        if self.zupt_on_hold and self._hold and v_hat < 0.05:
            self.on_measurement("zupt", 0.0, t)

        if not self.aligned:
            cmd = self.mapper.command(float(self.ekf.x[DELTA]), 0.0, v_hat, hold=True)
            return self._finish(t, cmd, np.array([self.ekf.x[DELTA], 0.0]), "not_aligned", 0.0, info)

        if self._k % self._plan_every == 0 or self.plan is None:
            out = self._plan(t)
            info["candidates"] = [c.diagnostics() for c in out.candidates]
            info.update(out.info)
        self._k += 1

        # 1.6 perception heartbeat (Jetson B): stale data -> brake, latched until rearm()
        if self.heartbeat is not None and self.heartbeat.stale():
            if not self._perception_stale:
                self.events.append((t, "perception_stale", self.heartbeat.age()))
            self._perception_stale = True
        if self._perception_stale:
            u = np.array([float(self.ekf.x[DELTA]), self.p.vehicle.a_comfort])
            cmd = self.mapper.command(u[0], u[1], v_hat, hold=v_hat < 0.05)
            self.mpc.reset()
            return self._finish(t, cmd, u, "perception_stale", 0.0, info)

        if self._hold:
            u = np.array([float(self.ekf.x[DELTA]), 0.0])
            cmd = self.mapper.command(u[0], 0.0, v_hat, hold=True)
            self.mpc.reset()
            return self._finish(t, cmd, u, "hold", 0.0, info)

        # physical emergency button (cuts the motor power): inferred from the motion, latched
        last = self.log[-1] if self.log else None
        if last is not None and last.cmd is not None:
            c = last.cmd
            a_exp = self.mapper.inverse(c.steer_pct, c.brake_pct, c.throttle_pct, v_hat)[1]
            if self.estop.update(t, c.throttle_pct, a_exp) and \
                    not getattr(self, "_estop_reported", False):
                self.events.append((t, "physical_stop", self.estop.reason))
                self._estop_reported = True
        if self.estop.latched:
            u = np.array([float(self.ekf.x[DELTA]), self.p.vehicle.a_comfort])
            cmd = self.mapper.command(u[0], u[1], v_hat, hold=v_hat < 0.05)
            self.mpc.reset()
            return self._finish(t, cmd, u, "physical_stop", 0.0, info)

        # optional: autonomous driving only while a person walks beside the car
        if self.p.escort.require_escort and not self.escort.any_present():
            if not getattr(self, "_no_escort", False):
                self.events.append((t, "no_escort"))
            self._no_escort = True
            u = np.array([float(self.ekf.x[DELTA]), self.p.vehicle.a_comfort])
            cmd = self.mapper.command(u[0], u[1], v_hat, hold=v_hat < 0.05)
            self.mpc.reset()
            return self._finish(t, cmd, u, "no_escort", 0.0, info)
        self._no_escort = False

        # tracking supervisor
        d_ref, e_ref, _, _ = self.plan.reference(np.array([self.ekf.x[S]]))
        lost = (abs(self.ekf.x[D] - d_ref[0]) > self.p.mpc.max_lateral_error or
                abs(self.ekf.x[EPSI] - e_ref[0]) > self.p.mpc.max_heading_error)
        if lost:
            if not self._lost:
                self.events.append((t, "tracking_lost", float(self.ekf.x[D] - d_ref[0]),
                                    float(self.ekf.x[EPSI] - e_ref[0])))
            self._lost = True
            u = np.array([float(self.ekf.x[DELTA]), self.p.vehicle.a_comfort])
            cmd = self.mapper.command(u[0], u[1], v_hat, hold=v_hat < 0.05)
            self.mpc.reset()
            return self._finish(t, cmd, u, "tracking_lost", 0.0, info)
        self._lost = False

        x_bar = self.ekf.predict_ahead(self.p.vehicle.actuation_delay)
        res = self.mpc.solve(x_bar, self.u, self.path, self.plan, self._corridor)
        u = res.u0.copy()
        if self._emergency:
            u[1] = self.p.vehicle.a_emergency
        v_ref = float(self.plan.v_ref(np.array([x_bar[S]]))[0])
        cmd = self.mapper.command(u[0], u[1], v_hat, hold=False, v_ref=v_ref,
                                  dt=1.0 / self.p.rates.control)
        info["mpc_fallback"] = res.fallback
        info["mpc_pred"] = res.x_pred
        info["mpc_s"] = res.s_pred
        return self._finish(t, cmd, u, res.status, 1e3 * res.solve_time, info)

    def _finish(self, t, cmd, u, status, ms, info) -> MasterStatus:
        self.hw.send(cmd)
        self.ekf.set_command(np.array([cmd.delta_eff, cmd.a_eff]))
        self.u = u
        st = MasterStatus(t, self.state.value, self.ekf.x.copy(), self.ekf.std(), u.copy(), cmd,
                          status, ms, None if self.plan is None else self.plan.d_f,
                          self._emergency, info)
        self.log.append(st)
        return st

    def rearm(self) -> None:
        """Operator: the emergency button is released and it is safe to continue."""
        self.estop.rearm()
        self._estop_reported = False
        self._perception_stale = False          # re-latches next step if B is still silent
        self.events.append((self.ekf.t, "rearm"))

    def stop(self) -> None:
        self.hw.emergency_stop()