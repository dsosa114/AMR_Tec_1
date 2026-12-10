# AMR Tec 1

AMR Tec 1 is a collaborative Mechatronics Engineering and research project targeting real-world autonomous Ackermann navigation with ROS 2 Humble. The robot will use a mechanically coupled steering/traction drivetrain modeled as a bicycle model, 3D visual/LiDAR SLAM, and collision-free outdoor navigation between campus waypoints.

## Project Status

**Current Implementation Phase**: ✅ **Control System COMPLETE**

### Completed Components

| Package | Status | Purpose |
| --- | --- | --- |
| `amr_description` | ✅ Scaffolded | URDF/Xacro model, meshes, frames, RViz profiles |
| `amr_control` | ✅ **IMPLEMENTED** | Control nodes, ros2_control configuration, teleoperation |
| `amr_bringup` | ✅ **IMPLEMENTED** | Main orchestration launch, system composition |
| `amr_hardware` | 🔄 Scaffolded | Hardware drivers, sensor/actuator interfaces |
| `amr_interfaces` | 🔄 Scaffolded | Project-specific ROS messages, services, actions |
| `amr_localization` | 🔄 Scaffolded | State estimation, localization, map configuration |
| `amr_navigation` | 🔄 Scaffolded | Nav2 configuration, behavior trees, waypoint assets |
| `amr_perception` | 🔄 Scaffolded | LiDAR/camera processing, calibration, SLAM assets |
| `amr_simulation` | 🔄 Scaffolded | Simulation launch files, robot/world models |

### Control System Architecture

The control system is fully implemented with clean separation of concerns:

```
amr_bringup (Orchestration)
├─ amr_control (Control Strategy)
│  ├─ user_command_to_cmdvel (C++ node) - Bicycle model converter
│  ├─ joystick_controller (C++ node) - Joystick input converter
│  ├─ controller_manager.launch.py - ros2_control lifecycle
│  └─ joystick_teleop.launch.py - Optional teleoperation
├─ amr_description (Robot Structure)
│  └─ URDF/Xacro model with ros2_control interface
├─ robot_state_publisher (TF publishing)
└─ rviz2 (Visualization)
```

### Quick Start

**Autonomous mode (no teleop):**
```bash
source install/setup.bash
ros2 launch amr_bringup bringup_physical_platform.launch.py
```

**With joystick teleoperation:**
```bash
ros2 launch amr_bringup bringup_physical_platform.launch.py enable_teleop:=true
```

**Simulation mode:**
```bash
ros2 launch amr_bringup bringup_physical_platform.launch.py \
  use_sim_time:=true use_mock_system:=true
```

## Workspace layout

| Package | Responsibility | Status |
| --- | --- | --- |
| `amr_bringup` | ✅ Deployment launch files, configuration, RViz startup | COMPLETE |
| `amr_control` | ✅ Control configuration, controller nodes, teleoperation | COMPLETE |
| `amr_description` | 📋 URDF/Xacro model, meshes, frame config, RViz assets | Scaffolded |
| `amr_hardware` | 📋 Hardware drivers, actuator/sensor integration | Scaffolded |
| `amr_interfaces` | 📋 Project-specific ROS messages, services, actions | Scaffolded |
| `amr_localization` | 📋 State estimation, localization, map configuration | Scaffolded |
| `amr_navigation` | 📋 Nav2 configuration, behavior trees, waypoint assets | Scaffolded |
| `amr_perception` | 📋 LiDAR/camera processing, calibration, SLAM assets | Scaffolded |
| `amr_simulation` | 📋 Simulation launch, robot/world models, configuration | Scaffolded |

## Build and test

This repository is the `src/` directory of a ROS 2 workspace. From its parent directory:

```bash
cd ../..
colcon build
colcon test
colcon test-result --verbose
```

Build or test specific packages with:
```bash
colcon build --packages-select amr_control amr_bringup
colcon test --packages-select amr_control amr_bringup
```

**Current build status:**
- ✅ `amr_control` - Builds and tests cleanly
- ✅ `amr_bringup` - Builds and tests cleanly
- 📋 Other packages - Structural scaffolds (ready for implementation)

## Platform compatibility

The Jetson deployment target uses ROS 2 Humble, while development hosts may use ROS 2 Jazzy. Follow the [development-environment guide](docs/development-environments.md) for the compatibility policy, pinned external source import, released sensor/localization dependencies, and validation matrix.

## Control System Details

### Command Flow

The control system uses a unified command interface (`/amr_tec1/user_command`) that supports multiple input sources:

- **Autonomous Navigation**: Any autonomy node can publish to `/amr_tec1/user_command`
- **Joystick Teleoperation**: joy_node → joystick_controller → user_command (optional)
- **External Commands**: Manual ROS publishers or external systems

### Key Nodes

**ackermann_to_bicycle_controller** (amr_control)
- Converts steering and velocity commands to wheel commands
- Publishes `nav_msgs/Odometry` and optionally broadcasts odometry TF using `tf2_ros`

**user_command_to_cmdvel** (amr_control)
- Converts abstract user commands (velocity, steering angle) to Ackermann bicycle model commands
- Implements kinematic model: `ω = v × tan(δ) / L`
- Always runs in main bringup

**joystick_controller** (amr_control)
- Converts joystick input (Joy messages) to user commands
- Optionally launched when `enable_teleop:=true`
- Implements button/axis mapping for intuitive teleoperation

### Launch Configuration

Main launch file: `amr_bringup/launch/bringup_physical_platform.launch.py`

Launch arguments:
- `use_sim_time` (default: false) - Synchronize with Gazebo clock
- `use_ros_control` (default: true) - Activate ros2_control stack
- `use_mock_system` (default: true) - Use mock hardware for testing
- `enable_teleop` (default: false) - Enable joystick teleoperation

### Configuration Files

- **ego_params.yaml** (amr_control/config) - Shared parameters (track_width, velocity limits)
- **ros2_controllers.yaml** (amr_control/config) - Ackermann controller configuration

## Next Steps

The control system foundation is complete. The next phase involves:

1. **Hardware Integration** (`amr_hardware`)
   - Implement hardware drivers for motors, steering servo, sensors
   - Create hardware interface for ros2_control

2. **Perception System** (`amr_perception`)
   - LiDAR/camera processing pipeline
   - SLAM integration (3D visual/LiDAR)

3. **Localization** (`amr_localization`)
   - State estimation from sensor fusion
   - Localization with SLAM

4. **Navigation** (`amr_navigation`)
   - Nav2 stack configuration
   - Autonomous path planning and obstacle avoidance

5. **Simulation** (`amr_simulation`)
   - Gazebo integration
   - Sensor simulation
   - Hardware-in-the-loop testing

# COllABORATORS

amh19
