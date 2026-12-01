# rebe — autonomous navigation library for the AMR TEC 1 (preliminary v0.1)

Pure Python, no ROS, hardware-agnostic. Formulation: Frenet-frame kinematic
bicycle (rear axle, slip angle 0), EKF, quintic lattice planner, linear MPC
linearized at the last Kalman estimate. Low-speed parking-lot operation, forward
only, lane bounded by lines of traffic cones, static obstacles, no GNSS.

Spec: `claude/rebe_navigation_formulation_v1.md` in the Rebe project.

## The six modules

| # | Module | Package | What it does |
|---|---|---|---|
| 1 | EKF | `rebe.ekf` | State `[s, d, e_psi, v, delta, b_w]` in the maneuver frame. RK4 mean, generic `MeasurementModel` (h, H, R) with chi-square gating and Joseph update. Add a sensor by writing one model or using `LinearMeasurement(H, R)`. |
| 2 | Frenet frame | `rebe.frenet` | Model f(x,u,kappa), analytic Jacobians, exact ZOH discretization, `ReferencePath` (`StraightPath`; `TurnPath` reserved for the 90 deg module), body/local/Frenet transforms, frame reset (s = 0 per maneuver). |
| 3 | Perception | `rebe.perception` | Camera + LiDAR fusion of cones/obstacles, 2D scan clustering, body-frame cone-corridor fit (EKF lane measurement), Frenet `LaneModel` (corridor from the cone lines), static `ObjectMap` (removes obstacles that disappear). |
| 4 | Path planning | `rebe.planning` | Quintic d(s) lane change, lattice of 5 d_f candidates spread across the cone corridor, footprint collision check with adjustable `r_safe` / `r_safe_cone`, behavior FSM CRUISE / EVADE / STOP / WAIT (TURN reserved). |
| 5 | MPC | `rebe.mpc` | Delay-compensated, linearized at the Kalman estimate, LTI over the horizon, OSQP sparse QP, steering-rate / jerk / speed / soft corridor constraints, fallback to a controlled stop. |
| 6 | Control node / wrapper | `rebe.control` | `MasterController` schedules everything; `ActuatorMapper` (linear maps to the firmware's percents); `InterpreterSerial` (USB serial to the Interpreter in MODE SERIAL, with a PC-side deadline watchdog); `SimInterface`. |

`rebe.sim` is a closed-loop simulator (truth in world coordinates, actuator
delay, steering deadband, gain mismatch, sensor noise) used by the tests.

## Install and run

```bash
pip install -e .[dev]
pytest                                   # 20 tests incl. 3 closed-loop scenarios
python examples/run_scenarios.py         # writes scenarios.png
```

## Using it on the car (sketch)

```python
from rebe.config import load_params, DEFAULT_CONFIG_DIR
from rebe.control import MasterController, InterpreterSerial

P = load_params(DEFAULT_CONFIG_DIR / "vehicle.yaml", DEFAULT_CONFIG_DIR / "tuning.yaml")
hw = InterpreterSerial(P.hardware); hw.open()
master = MasterController(P, hw)

# sensor callbacks (drivers are out of scope), each with its own timestamp t:
master.on_encoder(v_mps, t)
master.on_gyro(wz_rad_s, t)                 # CCW positive
master.on_imu_heading(-radians(h_deg), t)   # BNO055 heading is clockwise
master.on_perception(camera_detections, lidar_clusters, t)
# control loop at P.rates.control (10 Hz):
status = master.step(t)
```

## Safety notes

* The Interpreter firmware has no serial watchdog yet: if the PC freezes or the
  USB cable drops, the last command stays latched. The PC-side watchdog in
  `InterpreterSerial` only covers a stalled master loop. **An operator must
  hold the RC deadman (CH3/CH5) in every test.**
* The steering servo's 4 % deadband limits lateral precision (about ±0.1 m in
  simulation).

## PENDING (all in `rebe/config/*.yaml` or module parameter dataclasses)

Vehicle geometry (L, overhangs), steering range/rate/lag, actuation delay, all
linear actuator-map coefficients, encoder gear ratio, sensor extrinsics, camera
detector and LiDAR model, fusion gates, cone size, corridor width and preferred
lane offset `d_pref`, perception latency compensation, 90 deg turn module,
firmware changes (serial watchdog, feedback forwarding).

## Prueba en modo sombra (`examples/prueba_sombra.py`)

Una persona maneja con el RC y el sistema completo corre con los sensores reales,
pero **no envía ningún comando** (no abre el puerto del Intérprete). Registra lo
que habría mandado para compararlo con lo que hizo el conductor.

* Las medidas del vehículo y la configuración de la prueba están en las primeras líneas del script.
* Lee el JSON del nodo de sensores (`pulsos`, `gz`, `yaw`, `timestamp`). La velocidad se calcula
  a partir de los pulsos, con `RELACION_ENGRANES`, porque el encoder está en el eje del motor.
* Percepción: `ninguna` (referencia = línea recta desde la pose de arranque), `udp` (el proceso
  de cámara/LiDAR envía JSON al puerto 5005) o `virtual` (conos y obstáculos definidos en el
  script, dibujados desde la pose estimada).
* Salida: `raw.jsonl` (repetible con `--replay`), `pasos.csv`, `eventos.json`, `resumen.json`, `sombra.png`.

```bash
python examples/prueba_sombra.py --percepcion virtual          # en el vehículo
python examples/generar_log_sintetico.py /tmp/raw.jsonl        # sin vehículo
python examples/prueba_sombra.py --replay /tmp/raw.jsonl --percepcion virtual
```

## 90° turn routine (`rebe/planning/turn.py`)

At an L-shaped cone corner the car sees a wall of cones ahead. The routine:

1. **Detects the corner from the cones (`CornerDetector`).**
   - A *wall* is ≥ 3 cones at about the same x that cross the corridor centerline.
   - The *open* side is the one whose cone line ends well before the wall, or where cones of the exit's inner line are seen. The other line must reach the wall.
   - Exactly one open side gives the turn direction. A T-junction (both sides open) or a dead end (neither) gives no turn: the car stops before the wall and waits.
   - It also estimates the exit width (it can differ from the entry width) and the exit centerline.
2. **Designs the path (`TurnDesigner`)**: straight → clothoid → arc → clothoid → straight (`TurnPath`), ending on the exit centerline.
   - 5 candidate radii, from R_min/0.85 up to R_min/0.85 + 4 m.
   - Clothoid length comes from the steering-rate limit at `v_turn`.
   - Each candidate is checked with the vehicle footprint against every cone and obstacle. The one with the most clearance wins.
3. **Executes it (`TurnRoutine`)**, with **s = 0 at the start of the routine** (a frame reset onto the new path).
   - Slows down to `v_turn` (0.5 m/s by default) before the first clothoid, and speeds back up after the second.
   - Re-designs with the refined corner estimate while still on the straight approach.
   - If something blocks the path: STOP/WAIT, then resume the same turn.
   - At the end: a new straight frame on the exit corridor (s = 0 again) and back to CRUISE.

Tuning lives in `turn:` in `tuning.yaml` / `TurnParams`. Demo: `python examples/run_turn_scenarios.py`.
Shadow test with a virtual corner: `ESCENARIO_VIRTUAL = "esquina_izquierda"` in `examples/prueba_sombra.py`.

## ZED 2i

* Stereo depth: camera detections carry a range, and its error is modeled as max(5 cm, 3 % of range).
* The 110° HFOV is the default field of view.
* `rebe.perception.zed_objects_to_detections` converts SDK object positions (RIGHT_HANDED_Z_UP_X_FWD, meters).
* `zed_pose_to_odometry` converts positional tracking into (v, ω) for `on_visual_odometry`.

## Two Jetsons, the RC-driven shadow test and the escort

```
 RC transmitter ~~> receiver --SBUS--> Interpreter RP2040 --CAN 250k--> steering / brake / powertrain
                                                              |
 Sensor RP2040 --USB--> JETSON A <--USB-CAN, LISTEN-ONLY------+
 LiDAR --Ethernet--> [switch] <--Ethernet--> JETSON A  (LiDAR + URDF + rebe Master / shadow tests)
                         ^
                         +--Ethernet--> JETSON B  (ZED 2i: cones + visual odometry --UDP 5005--> A)
```

* `examples/prueba_sombra_rc.py` (Jetson A). The operator drives with the RC, and the screen shows live what the RC commands next to what the system would command.
  * RC commands are read from the CAN bus in **listen-only** mode: 0x100/0x200/0x300/0x310/0x320/0x210/0x211, plus the real steering 0x101 and brake 0x201. The Interpreter's 2 Hz USB debug line is a fallback.
  * The real RC commands are the EKF input, and 0x101 is an EKF measurement.
  * Terminal dashboard (works over SSH); `--grafica` opens a live plot window.
  * Wiring, network setup and run instructions are in the script header.
* `examples/jetson_vision_emisor.py` (Jetson B). ZED 2i → cone detections with stereo range plus visual odometry, sent over UDP to Jetson A.
  * Detector: an HSV orange-cone baseline, or a hook for a trained model.
  * `--simulado` runs a network test without the camera.
* **Escort.** The person walking beside the car (emergency buttons on both sides) is recognized in a lateral band beside the body.
  * They are neither mapped nor a reason to stop.
  * Lane changes toward their side are blocked.
  * A person in front of the car is a normal obstacle.
  * In a turn: an escort closer than 1.5 m on the inner side, or 0.8 m on the outer side, is treated as an obstacle.
* `rebe.config.urdf.extrinsics_from_urdf` reads the camera and LiDAR poses from the vehicle URDF.

## Velodyne VLP-16 and the physical emergency stop

* **VLP-16** (`rebe.perception.velodyne`). Direct UDP decoder for port 2368 (factory IP 192.168.1.201; no ROS needed). It assembles each full rotation, keeps a height slice measured **above the ground** (using the mounting height `LIDAR_ALTURA` or the URDF), removes points on the car itself, and clusters the rest in 2D.
  * `pointcloud2_to_xyz` handles `/velodyne_points` if the ROS 2 driver is already running.
  * In `prueba_sombra_rc.py`: `--lidar velodyne_udp` (default) or `--lidar ros2_nube`.
* **Physical emergency buttons** cut the motor power, and nothing reports it to the computer. `rebe.control.estop.PhysicalStopDetector` infers it from the raw encoder/visual-odometry speed: the throttle is commanded but the car does not accelerate (deficit ≥ 0.3 m/s² over 1.5 s) or does not move (stall).
  * It **latches**: throttle 0 and brake held, so releasing the button cannot make the car lurch, until the operator calls `MasterController.rearm()`.
  * In the shadow tests the latch is off, because the human drives. The RC shadow dashboard shows "POSIBLE PARO FÍSICO" using the RC throttle instead.
