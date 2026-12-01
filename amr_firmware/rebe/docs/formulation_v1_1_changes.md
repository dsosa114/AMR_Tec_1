# Rebe — Formulation v1.1: changes since v1 (cone corridor + preliminary implementation)

This amends `rebe_navigation_formulation_v1.md`. Where the two disagree, this document wins. Everything not listed here is unchanged.

## A. Lane boundaries are lines of traffic cones (new §3.5 / module 3)

**Perception pipeline (camera + LiDAR fusion):**

1. **LiDAR:** the 2D scan is split into clusters by consecutive-point breakpoints (`cluster_scan`). Each cluster gives a centroid and an extent.
2. **Camera:** the detector outputs bearing, label and confidence, plus range if it has one. The detector model is PENDING.
3. **Fusion (`ConeFusion`):** camera detections are associated with LiDAR clusters by bearing as seen from the camera (gate 0.05 rad, PENDING), plus a range gate when the camera gives a range.
   - Matched: LiDAR position, camera label, confidence 1 − (1 − p_c)(1 − p_l).
   - LiDAR only: classified as a cone if its extent is 0.05–0.5 m, otherwise as an obstacle.
   - Camera only: kept only if it has a range.
   - Extrinsics and motion compensation between the two sensors are PENDING.
4. **Body-frame corridor fit (`LaneEstimator`):** cones in view are split left/right around the previous centerline, and a robust weighted line y = c₀ + c₁x is fitted per side.
   - The centerline is the mean of the two lines.
   - With only one side visible, the centerline is that line shifted by half the running width estimate (nominal 7 m, PENDING).
   - The result is the EKF measurement `LaneCenterMeasurement`: z = [−c₀,c·cos φ, −φ] with φ = atan c₁,c, i.e. the vehicle's offset and heading relative to the corridor centerline, h(x) = [d, e_ψ].
5. **Static object map (`ObjectMap`, Frenet frame):** nearest-neighbour association. Positions are averaged by inverse variance, with σ = σ_det + 0.03·range, because heading error grows into lateral error at long range. The accumulated weight is bounded so the estimate can still follow drift.
   - An object inside the field of view that hasn't been detected for 1 s is deleted. This is how "the obstacle is gone" is detected.
   - Objects outside the field of view (e.g. beside the car while passing) are kept until they are behind the car.
6. **Frenet corridor (`LaneModel`):** robust lines d = c₀ + c₁s fitted per side to the mapped cones (including ones no longer in view) give corridor(s) = [d_lo(s), d_hi(s)] (cone lines ∓ 0.10 m margin).
   - Cones within 0.4 m of a fitted line are flagged as boundary cones.
   - A cone inside the corridor is just another obstacle.
   - The corridor shifts with every frame reset.

**Cone lines are hard, non-crossable boundaries.** All cones also enter the collision check with their own adjustable safety radius **r_safe_cone** (default 0.3 m). Obstacles keep **r_safe** (default 0.5 m).

**Reference line and initialization.** The first valid corridor fit defines the reference line: d̂ and ê_ψ are set from it, so d = 0 is the corridor centerline. The IMU heading origin ψ₀ is latched only *after* this alignment. Latching it before the alignment left a 0.05 rad heading bias in simulation. The car holds the brake until it is aligned.

## B. Lattice of 5 candidates spread across the cone corridor (replaces §4.2's fixed offsets)

`lattice_mode: corridor` (default):

d_f ∈ [lo_eff, (lo_eff + d_pref)/2, d_pref, (d_pref + hi_eff)/2, hi_eff]

- lo_eff = max over the next 15 m of d_lo(s), plus clearance; hi_eff = min over the next 15 m of d_hi(s), minus clearance.
- Clearance = r_c + cone radius + r_safe_cone + k_σ√P_dd + 0.05 m. The outer candidates therefore never brush the cones.
- d_pref (PENDING, default 0 = corridor centerline) is always the middle candidate. Its offset is 0, which is how CRUISE is recognized.
- `lattice_mode: offsets` keeps v1's d_pref + o·Δd.

**Candidates are identified by lattice slot (0–4), not by their exact d_f.** The d_f values move by centimeters each tick as the corridor estimate updates. Comparing exact values restarted the lane change every 0.2 s in simulation. The hysteresis rule compares costs by slot.

When the active plan is running out (< 6 m left), it is extended with the same slot's fresh candidate. This counts as the same maneuver, so there is no frame reset.

## C. Collision footprint (corrects §4.3)

The n = 3 circles exactly cover the 2.0 × 1.08 m rectangle:
- centers at x_c = −l_rear + (i + ½)·L_tot/n;
- radius r_c = √((L_tot/2n)² + (w/2)²) = 0.634 m.

The corridor check requires every circle to stay inside [d_lo, d_hi].

## D. Steering map sign (corrects §6.2)

The firmware convention is 0 % = full left and 100 % = full right, and δ > 0 is a left turn. **Both gains are therefore negative**, k_L < 0 and k_R < 0. v1 incorrectly said k_L < 0 < k_R.

Placeholders: c₀ = 55 %, k_L = −122.2 %/rad, k_R = −100 %/rad.

The EKF receives the *effective* command, i.e. the inverse map of the rounded percent and the zone-dependent acceleration (a_coast while coasting).

## E. Implementation notes (v0.1 of the library)

- **MPC:** the QP is rebuilt with OSQP each cycle (≈ 280 variables) and warm-started from the shifted previous solution. Solve time in Python is 3–4 ms mean and < 16 ms max.
- **Closed-loop simulation** (truth in world coordinates, 0.15 s delay, 4 % steering deadband, ±15 % gain mismatch, sensor noise):
  - straight start 0.4 m off center → converges to about ±0.05 m;
  - static obstacle 18 m ahead → evades, keeps ≥ 0.63 m body clearance (r_safe = 0.5) and ≥ 0.66 m from the cones (r_safe_cone = 0.3), then returns to the centerline;
  - obstacle that appears 4 m ahead → STOP (stops 1.95 m before it) → WAIT → resumes 2 s after the obstacle is removed.
- The steering servo's 4 % deadband limits lateral precision to roughly ±0.1 m. Lowering it in the firmware is a candidate improvement.

## F. Fixes found while building the shadow test (2026-11-25)

- **IMU heading origin ψ₀**: the origin is now the circular mean of the first 20 BNO055 readings after alignment, instead of a single reading. In a replay, a single noisy sample (0.077 rad off) left a permanent e_ψ bias, and d drifted 4 m over 50 m. With the mean, the lateral error is ≤ 6 cm over 54 m.
- **MPC v ≥ 0 is now soft** (its own slack variable, same weights as the corridor slack). A hard v ≥ 0 combined with the jerk limit is infeasible when braking to a stop from a low speed.
- **Plan recheck lookahead**: the active plan is checked for at least `lookahead` (15 m) ahead, continuing straight at d_f past its last sample. Before this fix, an obstacle beyond the end of the plan was never seen as blocking.
- **Master switches for shadow mode**: `zupt_on_hold` (False in shadow mode, because the human may be driving while the system "holds") and `on_perception(..., ekf_update=False)`.

## G. Shadow test (`examples/prueba_sombra.py`)

A human drives with the RC. The full stack runs on the real sensors, and commands are computed and logged but **never transmitted**: `InterfazSombra` has no port.

- The EKF does not know the human's commands. It uses δ_cmd = δ̂ (random walk) and a = 0, with process noise raised to σ_a = 1.0 and σ_δcmd = 0.15. The gyro observes δ through v·tanδ/L.
- ZUPT is applied only when the encoder reads ~0 for more than 0.5 s.
- Perception modes:
  - `ninguna`: the reference is the straight line from the start pose;
  - `udp`: JSON from the camera/LiDAR process;
  - `virtual`: cones and obstacles in the start frame, rendered from the EKF pose. Their lane measurement has zero innovation and only bounds P_dd, the way real cones would.
- Metrics reported: system vs. human steering (RMS difference, correlation), time spent in each state, MPC solve time and fallbacks, emergencies it would have triggered, and EKF acceptance/rejection per sensor.

## H. 90° turn routine with clothoids (2026-11-25)

**Scene and inputs.** An L-shaped corner delimited by cones. The turn direction is **detected from the cones**, the exit width **can differ** from the entry width, and the turn speed is reduced and configurable (`v_turn` = 0.5 m/s).

**Corner detection** (in the current straight frame, x along the entry corridor):

- **Wall:** the nearest group of ≥ 3 cones with x within 0.8 m of each other. It must contain cones inside the corridor and on both sides of the centerline; the exit's inner line also has constant x, but it lies on one side only.
- **Side lines:** fitted with the corridor priors (y_c ± W/2); cones within 0.6 m count as inliers. For each side, the last inlier before the wall gives the gap to the wall.
- **Open side:** the line does not continue past the wall, the gap is ≥ 2.5 m, and either (a) the place where the next cone would be was inside the field of view and nothing was there (gap > 1.6 × cone spacing), or (b) ≥ 2 cones of the exit's inner line are seen beyond that side's line.
- **Closed side:** the gap is ≤ 1.6 × cone spacing.

| Result | Meaning | Action |
|---|---|---|
| `ok` | exactly one side open, the other closed | turn (after 3 consistent detections, 0.6 s) |
| `ambiguous` | T-junction, both open | stop before the wall, wait |
| `dead_end` | both closed | stop before the wall, wait |
| `narrow` | exit < 2.5 m | stop before the wall, wait |
| `wall` | not yet resolved | keep approaching with a stop point before the wall |

Geometry estimated from the cones: exit width W_e = s_wall − s_corner; exit centerline x_exit = (s_corner + s_wall)/2.

**Path design.**
- `TurnPath` = straight (l_in) → clothoid (L_c, κ: 0 → ±1/R) → arc (R·π/2 − L_c) → clothoid → straight (l_out). The heading is analytic; x and y are integrated with the midpoint rule at 1 cm.
- Tangent length T: the distance from the clothoid start to the intersection point (IP) of the entry and exit lines. It is computed from the built path, and equals R for a pure arc.
- The entry line passes through the car, and the exit line is the exit centerline. So l_in = x_IP − T, and it must be ≥ v·t_d + (v² − v_turn²)/(2a) + 0.3.
- Radii: R_lo = L/tan(δ_lim)/0.85, with δ_lim for the turning side (left/right asymmetry supported). Candidates: R_lo … R_lo + 4 m, 5 of them.
- L_c = max(1 m, v_turn·atan(L/R)/(η δ̇_max)), so the steering servo can follow.
- Footprint collision check against all cones (r_safe_cone) and obstacles (r_safe). Score = min(clearance, 1.5) + 0.05R. The best feasible candidate wins; if none is feasible, stop before the wall.

**Execution.**
- **Start:** frame reset at the car's position, s = 0 and d = 0 on the turn path. The object map is moved with a rigid transform (map objects are now stored in local Cartesian coordinates, which is exact on curved paths).
- **During the turn:**
  - The lane-centre EKF measurement and the lane-model update are suspended, because the straight-corridor fit is invalid at an L-corner. The EKF runs on IMU, gyro, encoder and ZED visual odometry.
  - The MPC tracks the turn path with κ(s) in its model and δ_ff = atan(Lκ), inside a ±1.5 m corridor.
- **Approach:** re-design is allowed until 2 m before the first clothoid.
- **End:** at s ≥ s_turn_end + 3 m, a new straight frame starts on the exit centerline (s = 0, ψ₀ += ±π/2). The lane model is restarted with W_e and ignores cones behind the new origin. The car returns to CRUISE.

**Closed-loop simulation** (entry 7 m, exit 6 m, cones every 3 m, ZED-like perception):

| Scenario | Result |
|---|---|
| Left turn | R = 4.29 m; ends on the exit centerline (±0.03 m) at +90°; ≥ 2.1 m from every cone |
| Right turn | R = 3.29 m; ±0.13 m, −90°; ≥ 1.9 m from every cone |
| T-junction | stops before the wall and waits |
| Obstacle appears inside the turn | STOP → WAIT → resumes the same turn after it is removed |

## I. Other changes in this round

- **ZED 2i.**
  - Camera detections carry stereo range, with σ = max(5 cm, 3 % of range). The fusion's range gate is max(1 m, 3σ).
  - Field of view: ±55°, 15 m.
  - Helpers: `zed_objects_to_detections` and `zed_pose_to_odometry`. The forward camera velocity equals the rear-axle speed, so the mounting offset does not bias v.
- **Object confirmation.** A map object is used for planning only after **3 detections**. A single far detection at the edge of the field of view had blocked an evasion.
- **Outer lattice candidates** now keep 0.30 m extra margin from the cone lines (was 0.05 m).
- **Tracking supervisor.** If |d − d_ref| > 2 m or |e_ψ − e_ψ,ref| > 0.8 rad, the linear MPC is no longer meaningful: the car stops in a controlled way and logs a `tracking_lost` event. In shadow mode this is reported as time outside the trajectory.

## J. Escort: the person walking beside the vehicle (2026-11-26)

The AMR has a physical emergency button on each side, so a person walks next to it during tests. The LiDAR sees this person continuously. Treated as a static obstacle, they would block every path and leave the car stopped forever, because it cannot drive around someone who walks with it. (Simulation without the filter: the car stops at 3.4 s and waits indefinitely.)

**Escort band** (body frame, each allowed side):
- x from −l_rear − 1.5 m to l_front + 0.3 m;
- 0.1 m ≤ |y| − w/2 ≤ 2.0 m;
- the detection is not a cone, and its size is ≤ 1.0 m.

A detection in the band counts as the escort if it is close (< 0.7 m) to the escort's **body-frame track**. Otherwise, if it matches a confirmed map object, it is a static object being passed, not the escort. This separates a box we drive past (fixed on the ground, so it slides backwards in the body frame) from the person, who moves with the car. (Without this rule, the person dragged a mapped obstacle along with the car.)

- **Escort.** Never mapped and never a reason to stop. It limits lane-change candidates: the lateral shift toward its side is at most max(gap − 0.5 m, 0.2 m). The 0.2 m tolerance lets the car make ordinary tracking corrections in its own lane; without it, the car stopped every time the person's gap fluctuated. The active plan is re-checked with the same rule.
- **Too close for the current maneuver.** In a turn, an escort closer than 1.5 m on the inner side, or closer than 0.8 m on the outer side (the front corner swings out about 0.3 m), becomes a **transient obstacle** for that planning tick only. The normal logic then stops the car, and the person is still never mapped, so a walking person leaves no "ghosts".
- **A person in front** of the car (outside the band) is a normal obstacle.
- **Optional `require_escort`:** autonomous driving is allowed only while an escort is detected.

Simulation results:

| Scenario | Result |
|---|---|
| Escort on the left + obstacle in the lane | evades to the right, never stops, does not move back toward the escort |
| Left turn, escort on the outer side at 1.0 m | the turn completes |
| Left turn, escort on the inner side at 1.0 m | stops and waits |

## K. Two Jetsons and the RC-driven shadow test (2026-11-26)

**Jetson A: LiDAR + URDF + the rebe Master.**
- LiDAR over Ethernet through the switch. Clusters come from ROS 2 LaserScan or PointCloud2 (a height slice of the cloud), or over UDP.
- The sensor RP2040 is connected by USB.
- The CAN bus is connected through a USB-CAN adapter (gs_usb/candleLight) or the Jetson's native CAN with a 3.3 V transceiver, in **listen-only** mode (`ip link set can0 type can bitrate 250000 listen-only on`). Firmware facts: 250 kbit/s, standard IDs, 1 byte per message; the Interpreter rebroadcasts the RC commands every 20 ms.
- Camera and LiDAR extrinsics can be read from the URDF (`extrinsics_from_urdf`, which composes the fixed joints and projects onto the ground plane, relative to the rear axle).

**Jetson B: ZED 2i.**
- Cone detection (HSV baseline or a trained model) gives a 3D position from the median of the XYZ point cloud inside the box.
- The ZED's positional tracking gives visual odometry (v, w).
- Everything is sent over UDP to Jetson A as one JSON per frame, including its age. No clock synchronization is needed: Jetson A subtracts the age from the arrival time.
- Camera and LiDAR are fused on Jetson A when their timestamps are within 0.15 s of each other.

**RC shadow test.**
- The EKF input is the real RC command, converted to (δ, a) with the inverse of the linear actuator maps. 0x101 is a `SteeringFeedback` measurement.
- Process noise σ_a = 0.5 and σ_δ = 0.05 (versus 1.0 / 0.15 when the commands are unknown).
- Live terminal dashboard: RC versus the system's would-be commands, the EKF state, planner state and turn, escort on each side, sensor rates, and warnings (no RC data, emergency, enable = 0, reverse, wrong Interpreter mode).
- `rc.csv` and summary metrics: steering RMS difference and correlation, and how often throttle and brake agree.
- Replay of the synthetic log: 99.8 % of the steps have RC data, 1000/1000 steering-feedback updates are accepted, and 0 commands are transmitted.

**Other changes.**
- The MPC accepts a last iterate that hit the maximum iteration count if its residuals are below 1e-3 (primal) and 1e-2 (dual).
- The shadow tests allow fewer than 1 % real-time fallbacks, because solve time depends on CPU load.

## L. Velodyne VLP-16 and inference of the physical emergency stop (2026-11-26)

**LiDAR: Velodyne VLP-16** (on Jetson A through the shared switch; factory IP 192.168.1.201, data on UDP 2368).

- **Direct decoder.** Each 1206-byte packet has 12 blocks; each block starts with the 0xFFEE flag and an azimuth in 0.01°, followed by 32 returns (distance in 2 mm units plus reflectivity), i.e. two firings of the 16 lasers. The second firing's azimuth is interpolated halfway to the next block.
  - Laser elevations: −15, 1, −13, 3, −11, 5, −9, 7, −7, 9, −5, 11, −3, 13, −1, 15°.
  - Coordinates as in the ROS driver: x = d·cosω·cosα, y = −d·cosω·sinα, z = d·sinω (azimuth grows clockwise, so 90° is on the right).
  - Single-return mode only (Strongest or Last).
- **Rotation assembly:** a full scan is closed when the azimuth wraps.
- **CloudFilter:**
  - keeps points between 0.10 and 1.80 m **above the ground**, using the LiDAR mounting height (`LIDAR_ALTURA`, PENDING, or URDF link z + base height);
  - keeps ranges ≤ 20 m;
  - removes points inside the vehicle box + 0.15 m (the car itself);
  - thins the slice on a 5 cm grid and clusters it in 2D.
- **ROS 2 alternative:** `/velodyne_points` (PointCloud2), parsed with a numpy structured dtype instead of per-point Python loops.
- **Do not** run the ROS driver and the direct decoder at the same time if the sensor sends unicast: two sockets on port 2368 would split the packets between them.

**Physical emergency stop.** The two buttons cut the traction-motor power; the CAN nodes, the brake and the steering keep working, and nothing reports the press. Without detection, the MPC would keep raising the throttle while the car slows, and the car would lurch forward when the button is released.

- **Inferred from the raw speed** (encoder / visual odometry), not from the EKF: in autonomous mode the EKF speed is pulled toward the commanded acceleration (observed: 0.64 m/s estimated against 0.36 m/s true during a press).
- **Stall test:** throttle > t0 + 5 % for 1.5 s while every measured speed is < 0.1 m/s.
- **No-traction test:** over 1.5 s the throttle was on the whole time, with a mean expected acceleration (from the inverse throttle map) ā ≥ 0.1 m/s². It triggers if the least-squares slope of the raw speed is ≤ min(ā − 0.3, 0).
- **Latch:** throttle 0 and brake held until `rearm()` (operator). Simulated press from 10 to 14 s: detected at 11.4 s; the car stays stopped after the release; it resumes only after the re-arm at 22 s.
- **No false alarms** in 18 normal runs (6 scenarios × 3 seeds, including starts from rest).
- **Shadow tests:** the master latch is disabled (the human drives). The RC shadow test runs a second detector on the RC throttle and shows a warning, which clears when the throttle is released. Detected 2.2 s after a simulated press, with no false alarm in the log without a press.
- Thresholds are PENDING tuning with the real throttle map.

**CAN adapter:** pending. Both the USB-CAN adapter and the Jetson's native CAN + transceiver remain documented.

## M. Real geometry from the AMR_Tec_1 URDF (2026-11-30)

Source: `dsosa114/AMR_Tec_1/amr_description` (xacros + STL meshes). The RTK is ignored.

**Measured:**

| Quantity | Value | Source |
|---|---|---|
| Wheelbase | 1.3999 m | wheel joints |
| Track | 0.98 m front, 0.896 m rear | wheel joints |
| Wheel radius | 0.288 m (the firmware uses 0.28) | wheel joints |
| Overhangs from the rear axle | 0.315 m rear, 1.685 m front | chassis mesh (length 2.00 m) |
| Width | 1.12 m body, **1.17 m over the front wheels** (collisions use 1.17) | chassis + wheel meshes |
| Body height | 0.62 m (documentation; the mesh gives ~0.65) | documentation |
| ZED 2i | 1.647 m forward, 0.883 m high; data origin = left lens, +0.06 m → y = 0.058 | URDF (ZED_link) |
| IMU | 1.430 m forward, 0.619 m high | URDF |
| VLP-16 | **x ≈ 1.30 m, height = AMR height + 0.12 m = 0.74 m** | team; both are variables |

The real LiDAR mount sits on the Jetsons and the switch, which are not in the URDF (the URDF puts the LiDAR at 1.535 m / 0.926 m).

**URDF notes (for the ROS 2 side):**
1. **base_link is not REP-103:** +Y is forward and +X to the right (SolidWorks export). rebe finds the rear axle and the direction of travel from the wheel joints (`vehicle_geometry_from_urdf`), so it does not depend on that orientation.
2. **Sensor links (ZED_link, Lidar-link, Imu_link) have rpy = 0**, so they inherit those CAD axes. The ZED SDK and the Velodyne driver publish data with x forward. rebe uses the URDF *positions* with `data_yaw = 0`. In ROS, the clouds and images will appear rotated by 90° until the frames are fixed.
3. **The generated `amr.urdf` lacks the `base_footprint → base_link` joint** (z 0.25), which leaves two root links, yet `display.launch.py` loads `amr.urdf`, not the xacro. rebe reads the `.xacro` directly, resolving its `$(find …)` includes.

**Library changes:**
- `rebe.config.urdf`: `load_robot` (include-only xacro), `vehicle_geometry_from_urdf`, `extrinsics_in_body` (with `data_yaw` and a lateral lens offset), `height_above_ground`.
- New defaults: L = 1.40, l_rear = 0.315, l_front = 1.685, width = 1.17, height = 0.62, wheel radius = 0.288.
- `prueba_sombra.py`: `ALTURA_AMR`, `LIDAR_SOBRE_AMR` and `LIDAR_ALTURA = ALTURA_AMR + LIDAR_SOBRE_AMR`, LiDAR x = 1.30, ZED from the URDF.
- `prueba_sombra_rc.py`: `URDF_RUTA` points to `amr.urdf.xacro`. Geometry and camera come from the URDF; the LiDAR always comes from the variables.
- **MPC fix:** at standstill the previous acceleration is taken as max(a, 0). After a latched stop (a = −1), restarting the jerk ramp from −1 made the QP ill-conditioned (repeated solver time-outs, and the car did not restart after the re-arm).
- With L = 1.40 the minimum turn radius rises to 3.41 m. Turns in simulation: R = 4.41 m (left) and 3.41 m (right), both ending on the exit centerline at ±90°.

## N. URDF update 1ce9b44 (2026-11-30): base_link is now REP-103

**Orientation in use (xacro `amr.urdf.xacro`, which is what `display.launch.py` loads now):**
- `base_footprint` → `base_link`: z = +0.25 m, no rotation.
- **`base_link`: x forward, y left, z up (REP-103).** The CAD chassis mesh is turned with visual rpy = (0, 0, −π/2).
- Front wheels: `base_link` → `*_steering_link` (fixed, yaw −π/2) → `front_*_steering_joint` (revolute about z, ±0.5236 rad = ±30°) → `*_axle_carrier` → wheel.
- Rear wheels: yaw +π/2.
- **Sensor links** (`ZED_link`, `Lidar-link`, `RTK_link`): positions are in REP-103, but each joint has **yaw −π/2** so the CAD mesh displays correctly. The link frame therefore has **x to the right and y forward**. The drivers' data frames (x forward) must be child frames with yaw +π/2 relative to these links, or hang directly from `base_link` with yaw 0. rebe uses the positions and data_yaw = 0.

**Geometry (unchanged):**
- wheelbase 1.3999 m;
- track 0.98 m front, 0.896 m rear;
- wheel radius 0.288 m;
- rear axle 0.686 m behind `base_link`.

**Sensors from the rear axle:**

| Sensor | Forward | Lateral | Height |
|---|---|---|---|
| ZED (left lens) | 1.647 m | +0.058 m | 0.883 m |
| VLP-16 in the URDF | 1.535 m | — | 0.926 m |

The real VLP-16 mount stays as variables: x = 1.30 m, height 0.62 + 0.12 m.

**Things to check in the URDF:**
1. **Imu_joint:** xyz = (−0.744, −0.0007, 0.369). With the same transformation as the other sensors it should be (+0.744, −0.0007). The current value puts the IMU 0.06 m *behind* the rear axle instead of 1.43 m ahead. Its rpy also lacks the −π/2 the other sensors have.
2. `mobile_base.xacro` still uses `Chasis_link.STL` (the version that included the sensors), not `Chasis_link_corrected.STL`.
3. `amr.urdf` (generated) is stale: it still has the old orientation (+Y forward), with only `base_joint` added.
4. The URDF steering limits are ±30°. If they were measured on the car, they would settle δ_max (0.45 rad is used now).

**rebe:** the xacro reader now supports parameter-less macros, properties and `${…}` expressions (pi, math). Results are identical to the previous URDF.
