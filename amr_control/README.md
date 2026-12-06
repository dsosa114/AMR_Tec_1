# `amr_control`

Owns the control-layer configuration and node implementations that convert motion commands into the AMR's equivalent bicycle-model steering and traction commands. This package includes teleoperation inputs and kinematic bicycle-model command translation for Ackermann steering.

## Package Status

**Current State**: ✅ **COMPLETE** - All core components implemented and tested  
**Build Status**: ✅ Passes `colcon build` cleanly  
**Test Status**: ✅ Passes `colcon test` (all linters: flake8, copyright, cpplint)  
**Compatibility**: ROS 2 Humble (production), ROS 2 Jazzy (development)

> **Note**: This package provides the foundation for autonomous navigation and manual teleoperation. Future enhancements listed in [Future Work](#future-work) are optional extensions.

## Implemented Components

### `user_command_to_cmdvel` Node
Converts user teleoperation commands to Ackermann bicycle-model velocity commands.

**Subscriptions:**
- `/amr_tec1/user_command` (geometry_msgs/Vector3Stamped)
  - `vector.x`: desired linear velocity [m/s]
  - `vector.y`: desired steering angle [rad]

**Publications:**
- `/cmd_vel` (geometry_msgs/TwistStamped)
  - `twist.linear.x`: forward velocity [m/s]
  - `twist.angular.z`: angular velocity [rad/s] computed via bicycle model

**Parameters:**
- `track_width` (double, default: 0.896): wheelbase distance [m]
- `user_command_topic` (string): input subscription topic
- `cmd_vel_publish_topic` (string): output publication topic

**Kinematic Model:**
```
ω = v × tan(δ) / L
where:
  ω = angular velocity (rad/s)
  v = linear velocity (m/s)
  δ = steering angle (rad)
  L = track_width (m)
```

### `joystick_controller` Node
Converts joy_node joystick input to user command messages for teleoperation.

**Subscriptions:**
- `/joy` (sensor_msgs/Joy): standard ROS 2 joystick input

**Publications:**
- `/amr_tec1/user_command` (geometry_msgs/Vector3Stamped)
  - `vector.x`: velocity command [m/s]
  - `vector.y`: steering angle command [rad]

**Parameters:**
- `max_steering_angle` (double, default: 0.3): maximum steering angle [rad]
- `max_velocity` (double, default: 1.0): maximum forward velocity [m/s]
- `publish_topic` (string): output publication topic

**Button Mapping:**
- Button 4 (LB): Enable control (must hold)
- Button 5 (RB): Soft mode (reduces velocity to 15%)
- Button 0 (A): Reverse (negates velocity)
- Axis 0 (Left Stick L/R): Steering angle input (clamped to ±0.3 rad)
- Axis 5 (RT Trigger): Velocity input (0.5× normal mode, 0.15× soft mode)

## Directory Structure

| Directory | Current Status | Purpose |
| --- | --- | --- |
| `include/amr_control/` | ✅ **Implemented** | Node class definitions (user_command_to_cmdvel, joystick_controller) |
| `src/` | ✅ **Implemented** | Node implementations (C++ nodes) |
| `config/` | ✅ **Implemented** | ego_params.yaml (shared parameters), ros2_controllers.yaml (Ackermann configuration) |
| `launch/` | ✅ **Implemented** | controller_manager.launch.py, joystick_teleop.launch.py |

## Launch Files

### `controller_manager.launch.py`
Manages the ros2_control lifecycle and spawns controllers.

**Purpose:**
- Loads `ros2_controllers.yaml` configuration
- Starts controller_manager
- Spawns Ackermann drive controller
- Spawns joint state broadcaster and IMU sensor broadcaster

**Usage:**
```bash
ros2 launch amr_control controller_manager.launch.py use_sim_time:=false
```

### `joystick_teleop.launch.py`
Launches the teleoperation subsystem with joy_node and joystick_controller.

**Purpose:**
- Starts joy_node (joystick input reader)
- Starts joystick_controller (converts Joy → user_command)

**Usage:**
```bash
ros2 launch amr_control joystick_teleop.launch.py
```

**Note:** Normally invoked as an optional component from `amr_bringup` using `enable_teleop:=true`.

## Command Flow Architecture

### Autonomous Mode (External Command Source)
```
Your Autonomy Node
        ↓
Publish to: /amr_tec1/user_command (Vector3Stamped: v, θ)
        ↓
user_command_to_cmdvel (bicycle model conversion)
        ↓
Publish to: /cmd_vel (TwistStamped: linear.x, angular.z)
        ↓
ros2_control Controller Manager
        ↓
Hardware/Simulation (motors, steering servo)
```

### Teleoperation Mode (Joystick Input)
```
Joystick Input
        ↓
joy_node (from ros2 joy package)
        ↓
/joy (sensor_msgs/Joy)
        ↓
joystick_controller (converts Joy → Vector3Stamped)
        ↓
/amr_tec1/user_command (Vector3Stamped)
        ↓
[Same as autonomous mode above]
```

## Configuration

### `ego_params.yaml`
Shared parameters loaded by all amr_control nodes:

```yaml
user_command_to_cmdvel:
  ros__parameters:
    track_width: 0.896              # Vehicle wheelbase [m]
    user_command_topic: "/amr_tec1/user_command"
    cmd_vel_publish_topic: "/cmd_vel"

joystick_controller:
  ros__parameters:
    max_steering_angle: 0.3         # Maximum steering angle [rad]
    max_velocity: 1.0               # Maximum linear velocity [m/s]
    publish_topic: "/amr_tec1/user_command"
```

### `ros2_controllers.yaml`
Controller configuration loaded by controller_manager:
- Ackermann steering controller (subscribes to `/cmd_vel`)
- Joint state broadcaster (publishes `/joint_states`)
- IMU sensor broadcaster (publishes IMU feedback)

## Build & Test

Build this package only:
```bash
colcon build --packages-select amr_control
```

Test this package:
```bash
colcon test --packages-select amr_control
```

All linting checks (ament_lint_auto) pass cleanly with strict compiler flags (`-Wall -Wextra -Wpedantic`).

## Integration with `amr_bringup`

This package is composed into the main bringup system:

```bash
# Autonomous mode (default, no teleop)
ros2 launch amr_bringup bringup_physical_platform.launch.py

# With joystick teleoperation enabled
ros2 launch amr_bringup bringup_physical_platform.launch.py enable_teleop:=true

# Simulation mode
ros2 launch amr_bringup bringup_physical_platform.launch.py \
  use_sim_time:=true use_mock_system:=true
```

The bringup launch file:
- Loads and starts `controller_manager.launch.py`
- Always runs `user_command_to_cmdvel` node
- Optionally runs `joystick_teleop.launch.py` (if `enable_teleop:=true`)
- Provides high-level configuration via launch arguments

## Future Work

**Planned enhancements** (optional extensions):

1. **Advanced Controllers**
   - Custom velocity profiling or smoothing controllers
   - Path tracking controller
   - Obstacle avoidance integration

2. **Parameter Server Integration**
   - Centralized parameter management for robot-specific values
   - Per-environment configuration overrides

3. **Testing & Calibration**
   - Unit tests for kinematic bicycle model
   - Teleoperation integration tests with hardware-in-the-loop
   - Calibration tools for steering model

4. **Additional Teleoperation Inputs**
   - Keyboard teleoperation node
   - Web-based teleoperation interface
   - Multiple joystick support

5. **Performance Tuning**
   - Deadzone calibration for joystick input
   - Velocity ramp limiting
   - Steering rate limiting

## Dependencies

| Dependency | Type | Purpose |
| --- | --- | --- |
| `rclcpp` | build, link | ROS 2 C++ client library |
| `geometry_msgs` | build, link | Twist, Vector3Stamped message types |
| `sensor_msgs` | build, link | Joy message type for joystick input |
| `std_msgs` | build | Standard message types |
| `nav_msgs` | build, link | Odometry message type |
| `tf2_ros` | build, link | Odometry transform broadcaster |

## Notes

- This package is part of the AMR Tec 1 control subsystem
- Coordinate with `amr_description` and `amr_hardware` for consistency
- Teleoperation is optional; production navigation may use `amr_navigation` or external motion planning
- All code follows strict ROS 2 and C++17 conventions per repository standards

