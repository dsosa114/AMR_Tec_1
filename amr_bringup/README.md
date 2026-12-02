# `amr_bringup`

Top-level launch and deployment configuration for AMR Tec 1.

**Current State**: ✅ **COMPLETE** - Main orchestration system fully implemented and tested  
**Build Status**: ✅ Passes `colcon build` cleanly  
**Test Status**: ✅ Passes `colcon test` (all linters)  

This package starts the shared robot description, `ros2_control` controller stack, optional teleoperation subsystem, and RViz for the physical-platform bringup. Deployment-specific hardware settings belong in `amr_hardware`; subsystem configuration remains in `amr_control`, `amr_description`, `amr_localization`, `amr_navigation`, `amr_perception`, and `amr_simulation`.

## Contents

| Directory | Purpose |
| --- | --- |
| `launch/` | Top-level launch files for robot deployment |
| `config/` | Robot-specific launch parameters and remappings |
| `rviz/` | RViz startup profiles |

## Composed Subsystems

This launch file composes multiple subsystems from other packages:

| Subsystem | Package | Component | Purpose |
| --- | --- | --- | --- |
| Robot State Publisher | `robot_state_publisher` | Node | Publishes TF tree from URDF |
| Controller Manager | `amr_control` | `controller_manager.launch.py` | Manages ros2_control lifecycle |
| Command Converter | `amr_control` | `user_command_to_cmdvel` node | Converts user_command → cmd_vel |
| Teleoperation (Optional) | `amr_control` | `joystick_teleop.launch.py` | joy_node + joystick_controller |
| Visualization | `rviz2` | Node | 3D robot visualization |

## Command Architecture

The system supports multiple command sources through a unified interface:

```
Autonomous Planner     Joystick Input         Manual Command
        ↓                   ↓                        ↓
   Publishes to /amr_tec1/user_command (Vector3Stamped)
                           ↓
                user_command_to_cmdvel (bicycle model)
                           ↓
                   /cmd_vel (TwistStamped)
                           ↓
                   ros2_control Manager
                           ↓
                   Hardware/Simulation
```

## Physical-platform launch

Start the bringup with the default mock hardware configuration:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch amr_bringup bringup_physical_platform.launch.py
```

The launch file orchestrates:

- Processes `amr_description/urdf/amr.urdf.xacro` URDF/Xacro model
- Starts `robot_state_publisher` (publishes `/tf` and `/tf_static`)
- Includes `amr_control/launch/controller_manager.launch.py` (ros2_control stack)
- Starts `user_command_to_cmdvel` node (command converter)
- **Optionally** includes `amr_control/launch/joystick_teleop.launch.py` (if `enable_teleop:=true`)
- Starts RViz with `amr_description/rviz/display_config.rviz`

### Launch arguments

| Argument | Default | Description |
| --- | --- | --- |
| `use_sim_time` | `false` | Use ROS simulation clock (Gazebo) instead of system clock |
| `use_ros_control` | `true` | Generate and spawn ros2_control controllers |
| `use_mock_system` | `true` | Use `mock_components/GenericSystem` for testing (no real hardware) |
| `enable_teleop` | `false` | Enable joystick teleoperation (joy_node + joystick_controller) |

### Usage Examples

**Autonomous mode (default, no teleoperation):**
```bash
ros2 launch amr_bringup bringup_physical_platform.launch.py
```
Disables teleop to save CPU. External nodes can publish to `/amr_tec1/user_command`.

**Manual teleoperation mode:**
```bash
ros2 launch amr_bringup bringup_physical_platform.launch.py enable_teleop:=true
```
Enables joystick input via joy_node and joystick_controller.

**Simulation mode with Gazebo:**
```bash
ros2 launch amr_bringup bringup_physical_platform.launch.py \
  use_sim_time:=true \
  use_mock_system:=true
```
Uses simulated clock (synchronized with Gazebo) and mock hardware interface.

**Real hardware mode:**
```bash
ros2 launch amr_bringup bringup_physical_platform.launch.py \
  use_mock_system:=false
```
Requires hardware drivers to be loaded and functional (see `amr_hardware`).

## Configuration Files

| File | Purpose |
| --- | --- |
| `launch/bringup_physical_platform.launch.py` | Main orchestration launch file |
| `rviz/display_config.rviz` | RViz visualization profile |

## Build and test

Build the workspace from its parent directory:

```bash
cd ../..
colcon build
```

Build or test this package:

```bash
colcon build --packages-select amr_bringup
colcon test --packages-select amr_bringup
colcon test-result --verbose
```

The Humble Jetson environment is the production target. Development may use Jazzy, but deployment changes must also be validated in Humble. See `../docs/development-environments.md` for the environment and dependency compatibility policy.

## Dependencies

**Runtime Dependencies:**
- `amr_description` - URDF, RViz configuration
- `amr_control` - Control nodes and launch files
- `robot_state_publisher` - TF tree publisher
- `rviz2` - 3D visualization

**Build Dependencies:**
- `ament_cmake` - CMake integration

## Troubleshooting

**Launch fails with "controller_manager not found":**
- Ensure `amr_control` package is built: `colcon build --packages-select amr_control`
- Verify package is sourced: `source install/setup.bash`

**No joystick input:**
- Check joystick is connected: `ls /dev/input/js*`
- Install joy package if missing: `sudo apt install ros-jazzy-joy`
- Enable teleop explicitly: `enable_teleop:=true`

**Motors not responding:**
- Verify mock_system setting: check if `use_mock_system:=true` (testing) or `use_mock_system:=false` (real hardware)
- Check hardware drivers are loaded (if using real hardware)
- Monitor `/cmd_vel` topic: `ros2 topic echo /cmd_vel`

## Future Work

**Planned enhancements:**
1. Additional launch configurations for different environments
2. Hardware-in-the-loop simulation integration
3. Advanced deployment scenarios (multi-robot, distributed compute)
4. Performance profiling and optimization
5. Safety checks and emergency stop integration
