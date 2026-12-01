# `amr_bringup`

Top-level launch and deployment configuration for AMR Tec 1.

This package starts the shared robot description, `ros2_control` controller
stack, and RViz for the physical-platform bringup. Deployment-specific
hardware settings belong in `amr_hardware`; subsystem configuration remains
in `amr_control`, `amr_description`, `amr_localization`, `amr_navigation`,
`amr_perception`, and `amr_simulation`.

## Contents

| Directory | Purpose |
| --- | --- |
| `launch/` | Top-level launch files for robot deployment |
| `config/` | Robot-specific launch parameters and remappings |
| `rviz/` | RViz startup profiles |

## Physical-platform launch

Start the bringup with the default mock hardware configuration:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch amr_bringup bringup_physical_platform.launch.py
```

The launch file:

- processes `amr_description/urdf/amr.urdf.xacro`;
- starts `robot_state_publisher`;
- starts the `ros2_control` controller manager;
- spawns the joint-state broadcaster and Ackermann steering controller;
- remaps controller odometry to `/odom` and velocity commands to `/cmd_vel`;
- starts RViz with `amr_description/rviz/display_config.rviz`.

### Launch arguments

| Argument | Default | Description |
| --- | --- | --- |
| `use_sim_time` | `false` | Use the ROS simulation clock instead of the system clock |
| `use_ros_control` | `true` | Generate the `ros2_control` description and spawn controllers |
| `use_mock_system` | `true` | Use `mock_components/GenericSystem` for local testing |

Example mock configuration with the simulation clock enabled:

```bash
ros2 launch amr_bringup bringup_physical_platform.launch.py \
  use_sim_time:=true \
  use_ros_control:=true \
  use_mock_system:=true
```

Real hardware requires `use_mock_system:=false`. At present, this selects
`ackermann_hardware_interface/AckermannHardwareInterface` in the robot
description. The hardware interface has not yet been implemented and exported
by `amr_hardware`, so real hardware bringup is not ready for deployment.

## Build and test

Build the workspace from its parent directory:

```bash
cd ..
colcon build
```

Build or test this package:

```bash
colcon build --packages-select amr_bringup
colcon test --packages-select amr_bringup
colcon test-result --verbose
```

The Humble Jetson environment is the production target. Development may use
Jazzy, but deployment changes must also be validated in Humble. See
`../docs/development-environments.md` for the environment and dependency
compatibility policy.
