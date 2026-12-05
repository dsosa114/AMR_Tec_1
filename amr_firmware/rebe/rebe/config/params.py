"""
Parameter containers for the whole library.

Every value here is a default. Values marked PENDING in the spec are placeholder
estimates for low-speed parking-lot operation; override them from YAML with
:func:`load_params` once the vehicle has been measured.

All units are SI (m, s, rad, m/s, m/s^2) except inside :class:`MappingParams`,
which converts to the firmware's percent commands.
"""
from __future__ import annotations

import copy
import dataclasses
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Mapping

import yaml


@dataclass
class VehicleParams:
    wheelbase: float = 1.40            # L [m]                 (URDF AMR_Tec_1: 1.3999)
    l_rear: float = 0.315              # rear axle -> rear bumper [m]  (chassis mesh)
    l_front: float = 1.685             # rear axle -> front bumper [m] (chassis mesh)
    width: float = 1.17                # over the front wheels [m] (body 1.12; used for collisions)
    height: float = 0.62               # body height above the ground [m] (documentation)
    delta_max: float = 0.45            # max left steer [rad]          PENDING
    delta_min: float = -0.45           # max right steer [rad]         PENDING
    delta_rate_max: float = 0.35       # servo slew [rad/s]            PENDING
    tau_delta: float = 0.30            # servo lag [s]                 PENDING
    actuation_delay: float = 0.15      # command -> motion [s]         PENDING
    v_max: float = 1.5                 # [m/s]
    a_max: float = 0.5                 # [m/s^2]
    a_comfort: float = -1.0            # normal braking [m/s^2]
    a_emergency: float = -2.5          # emergency braking [m/s^2]     PENDING
    jerk_max: float = 1.0              # [m/s^3]
    a_coast: float = -0.15             # rolling-resistance decel [m/s^2] PENDING

    @property
    def length(self) -> float:
        return self.l_rear + self.l_front

    @property
    def kappa_max(self) -> float:
        """Largest curvature the steering can produce (smallest side)."""
        d = min(abs(self.delta_max), abs(self.delta_min))
        import math
        return math.tan(d) / self.wheelbase


@dataclass
class EKFParams:
    dt: float = 0.02                   # predict step [s]
    sigma_a: float = 0.3               # accel input noise [m/s^2]
    sigma_delta_cmd: float = 0.05      # steering input noise [rad]
    sigma_bias_rw: float = 1e-4        # gyro bias random walk [rad/s/sqrt(s)]
    # model-error spectral densities for s, d, e_psi  [unit^2/s]
    q_model: tuple = (0.01, 0.005, 0.002)
    # initial standard deviations for [s, d, e_psi, v, delta, b_w]
    sigma0: tuple = (0.01, 0.20, 0.05, 0.10, 0.05, 0.01)
    out_of_order_window: float = 0.2   # older measurements are dropped [s]
    sigma_s_reset: float = 1e-3        # std of s right after a frame reset [m]


@dataclass
class SensorNoise:
    encoder_v: float = 0.15            # [m/s]  (high variance)
    gyro: float = 0.02                 # [rad/s]
    imu_heading: float = 0.03          # [rad]
    camera_d: float = 0.10             # [m]
    camera_psi: float = 0.05           # [rad]
    vo_v: float = 0.10                 # [m/s]
    vo_w: float = 0.05                 # [rad/s]
    lidar_lateral: float = 0.05        # [m]
    steering_fb: float = 0.02          # [rad]
    zupt: float = 0.01                 # [m/s]
    gate_prob: float = 0.99


@dataclass
class EncoderParams:
    ppr: int = 10200                   # pulses per motor-shaft revolution
    wheel_radius: float = 0.288        # [m] URDF (firmware uses 0.28: verify with a distance test)
    gear_ratio: float = 1.0            # motor rev per wheel rev   PENDING


@dataclass
class PerceptionParams:
    # ZED 2i: 110 deg horizontal FOV, stereo depth up to 20 m (reliable ~15 m)
    fov_range: float = 15.0            # [m] obstacles closer than this are "in view"
    fov_half_angle: float = 0.96       # [rad] (55 deg = half of the ZED 2i HFOV)
    assoc_gate: float = 0.8            # [m] detection-to-obstacle association distance
    forget_time: float = 1.0           # [s] in-view obstacle not seen this long -> removed
    sigma_per_meter: float = 0.03      # detection std growth with range [m/m] (heading error)
    weight_memory: float = 20.0        # cap on accumulated weight (in units of one detection)
    min_obs_confirm: int = 3           # detections before an object is used for planning


@dataclass
class EscortParams:
    """
    Person walking beside the vehicle (within reach of the physical emergency buttons on
    each side). Detections in this lateral band are NOT static obstacles: they are not
    mapped and do not trigger STOP; instead they forbid lane changes toward that side.
    A person in front of the vehicle (outside the band) is a normal obstacle.
    All distances in the body frame (rear axle, x forward, y left).        PENDING tuning
    """
    enabled: bool = True
    sides: tuple = ("left", "right")   # sides where an escort may walk (one button on each side)
    gap_min: float = 0.10              # band starts this far from the body side [m]
    gap_max: float = 2.00              # ... and ends this far from the body side [m]
    behind: float = 1.50               # band extends behind the rear bumper [m]
    ahead: float = 0.30                # ... and ahead of the front bumper [m]
    max_extent: float = 1.00           # larger LiDAR clusters are not a person [m]
    lane_change_margin: float = 0.50   # lateral shift toward an escort must leave this gap [m]
    shift_tolerance: float = 0.20      # shifts up to this toward the escort are always allowed
                                       # (normal tracking corrections are not lane changes) [m]
    turn_inner_min_gap: float = 1.50   # in a turn, an escort on the INNER side needs this gap
    turn_outer_min_gap: float = 0.80   # ... and on the OUTER side (front corner swings out)
    hold_time: float = 0.50            # an escort is remembered this long after the last detection [s]
    person_radius: float = 0.30        # used when a too-close escort becomes a transient obstacle [m]
    require_escort: bool = False       # if True: autonomous driving only while an escort is present


@dataclass
class PlannerParams:
    v_cruise: float = 1.0              # [m/s]
    lane_width: float = 3.0            # [m]
    lattice_mode: str = "corridor"     # "corridor": spread 5 d_f across the cone corridor
                                       # "offsets":  d_pref + offsets * delta_d
    lookahead: float = 15.0            # corridor width is taken as the minimum over this [m]
    edge_margin: float = 0.30          # extra margin of the outer candidates from the cones [m]
    two_lanes: bool = True             # d_pref = centro del carril DERECHO (centro - ancho/4) y
                                       # candidata fija en el centro del carril IZQUIERDO (centro + ancho/4)
    road_width: float = 16.5           # ancho total del camino (ambos carriles) [m]; 0 = usar el medido
    evade_left_only: bool = True       # con two_lanes: rebasar SOLO cambiandose al carril izquierdo
    epsi_lc_max: float = 0.35          # rumbo maximo del cambio de carril [rad] (20 grados); 0 = sin limite
    return_margin: float = 2.0         # con two_lanes: regresar al derecho cuando la defensa trasera
                                       # ya paso el obstaculo por esta distancia [m]
    delta_d: float = 1.5               # lattice spacing in "offsets" mode [m]
    offsets: tuple = (-2, -1, 0, 1, 2) # multiples of delta_d ("offsets" mode)
    ds_lc_min: float = 6.0             # minimum lane-change length [m]
    s_hold: float = 10.0               # straight continuation after d_f is reached [m]
    ds_sample: float = 0.25            # sampling step [m]
    eta: float = 0.7                   # margin on curvature / steering-rate limits
    r_safe: float = 0.5                # SAFETY RADIUS [m]  <- single adjustable knob
    k_sigma: float = 2.0               # obstacle inflation per sigma of d
    n_circles: int = 3                 # footprint circles
    r_safe_cone: float = 0.3           # safety radius around cones [m]  <- adjustable
    d_pref: float = 0.0                # solo si two_lanes = False: offset fijo desde el centro del corredor [m]
    replan_eps: float = 0.15           # [m] restart quintic from previous plan if closer
    hysteresis: float = 0.10           # candidate switch requires 10 % lower cost
    m_stop: float = 1.0                # extra stop margin [m]
    a_stop: float = 0.6                # deceleration of the stop profile [m/s^2]
    t_clear: float = 2.0               # obstacle must be gone this long to resume [s]
    v_stopped: float = 0.05            # [m/s]
    # cost weights
    w_jerk: float = 1.0
    w_lat: float = 1.0
    w_kappa: float = 5.0
    w_clear: float = 2.0
    clear_lambda: float = 1.0          # [m]


@dataclass
class TurnParams:
    """90 degree turn routine at an L-shaped cone corner (direction detected from the cones)."""
    angle: float = 1.5707963267948966  # [rad] heading change
    v_turn: float = 0.5                # speed through the turn [m/s]        <- adjustable
    a_approach: float = 0.6            # deceleration to v_turn [m/s^2]
    n_radii: int = 5                   # candidate turn radii (like the 5-candidate lattice)
    radius_margin: float = 0.85        # R_lo = R_min / radius_margin  (R_min from max steering)
    radius_span: float = 4.0           # R_hi = R_lo + radius_span [m]
    clothoid_min: float = 1.0          # minimum clothoid length [m]
    l_out: float = 15.0                # straight after the turn [m]
    exit_settle: float = 3.0           # routine ends this far after the second clothoid [m]
    refine_margin: float = 2.0         # re-design allowed until this close to the clothoid start [m]
    corridor_half: float = 1.5         # MPC lateral band around the turn path [m]
    # corner detection
    wall_min_cones: int = 3            # cones needed to accept a wall ahead
    wall_s_tol: float = 0.8            # max spacing along s between wall cones [m]
    wall_min_span: float = 2.0         # minimum lateral extent of the wall [m]
    line_inlier: float = 0.6           # cone-to-line distance for side lines [m]
    gap_factor: float = 1.6            # side open if its line ends > gap_factor * cone spacing before the wall
    exit_width_min: float = 2.5        # narrower exits are rejected (stop) [m]
    exit_line_offset: float = 0.8      # exit-line cones lie this far beyond the inner line [m]
    confirm_ticks: int = 3             # consecutive consistent detections before committing
    detect_range: float = 20.0         # cones farther than this are ignored [m]


@dataclass
class MPCParams:
    dt: float = 0.1
    N: int = 40
    v_lin_min: float = 0.3
    q_d: float = 2.0
    q_psi: float = 1.0
    q_v: float = 1.0
    r_delta: float = 0.5
    r_a: float = 0.1
    r_ddelta: float = 5.0
    r_da: float = 1.0
    rho1: float = 1e3
    rho2: float = 1e4
    time_budget: float = 0.06          # [s]
    max_fallback: int = 3
    linearization: str = "kalman_estimate"   # reserved: "previous_solution"
    # tracking supervisor: beyond these errors the linear MPC is meaningless -> controlled stop
    max_lateral_error: float = 2.0     # |d - d_ref| [m]
    max_heading_error: float = 0.8     # |e_psi - e_psi_ref| [rad]


@dataclass
class MappingParams:
    # steering:  pct = c0 + k * delta   (k_left for delta >= 0, k_right for delta < 0)
    # firmware: 0 % = full LEFT, 100 % = full RIGHT, so both gains are negative
    steer_c0: float = 55.0             # straight-ahead [%]  (from firmware calibration)
    steer_k_left: float = -122.2       # [%/rad]  PENDING
    steer_k_right: float = -100.0      # [%/rad]  PENDING
    # throttle:  pct = t0 + kt * a + ktv * v
    throttle_t0: float = 25.0          # [%] motor deadband  PENDING
    throttle_kt: float = 20.0          # [%/(m/s^2)]         PENDING
    throttle_ktv: float = 10.0         # [%/(m/s)]           PENDING
    throttle_max: float = 100.0
    # brake:  pct = b0 + kb * (a_coast - a)
    brake_b0: float = 40.0             # BRAKE_MIN_EFFECTIVE in the Interpreter
    brake_kb: float = 20.0             # [%/(m/s^2)]         PENDING
    brake_hold: float = 70.0           # standstill hold [%]
    a_db: float = 0.05                 # throttle starts above this [m/s^2]
    a_hys: float = 0.03                # zone hysteresis [m/s^2]
    # optional speed PI correction on throttle (disabled by default)
    pi_kp: float = 0.0
    pi_ki: float = 0.0


@dataclass
class HardwareParams:
    port: str = "/dev/ttyACM0"
    baud: int = 115200
    send_rate: float = 20.0            # [Hz]
    deadline: float = 0.2              # master must feed a command within this [s]


@dataclass
class RateParams:
    control: float = 10.0              # MPC / master step [Hz]
    planner: float = 5.0               # [Hz]


@dataclass
class Params:
    vehicle: VehicleParams = field(default_factory=VehicleParams)
    ekf: EKFParams = field(default_factory=EKFParams)
    noise: SensorNoise = field(default_factory=SensorNoise)
    encoder: EncoderParams = field(default_factory=EncoderParams)
    perception: PerceptionParams = field(default_factory=PerceptionParams)
    escort: EscortParams = field(default_factory=EscortParams)
    planner: PlannerParams = field(default_factory=PlannerParams)
    turn: TurnParams = field(default_factory=TurnParams)
    mpc: MPCParams = field(default_factory=MPCParams)
    mapping: MappingParams = field(default_factory=MappingParams)
    hardware: HardwareParams = field(default_factory=HardwareParams)
    rates: RateParams = field(default_factory=RateParams)

    def copy(self) -> "Params":
        return copy.deepcopy(self)


def _apply(obj: Any, overrides: Mapping[str, Any], where: str = "") -> None:
    names = {f.name: f for f in dataclasses.fields(obj)}
    for key, val in overrides.items():
        if key not in names:
            raise KeyError(f"Unknown parameter '{where}{key}'")
        cur = getattr(obj, key)
        if dataclasses.is_dataclass(cur):
            _apply(cur, val, where=f"{where}{key}.")
        else:
            if isinstance(cur, tuple) and isinstance(val, list):
                val = tuple(val)
            setattr(obj, key, val)


def load_params(*yaml_paths: str | Path, overrides: Mapping[str, Any] | None = None) -> Params:
    """Defaults, then each YAML file in order, then ``overrides`` (nested dict)."""
    p = Params()
    for path in yaml_paths:
        with open(path, "r", encoding="utf-8") as fh:
            data = yaml.safe_load(fh) or {}
        _apply(p, data)
    if overrides:
        _apply(p, overrides)
    return p


DEFAULT_CONFIG_DIR = Path(__file__).parent