# OpenArm Bringup

This package provides launch files to bring up the OpenArm robot system.
Use an `openarm_description` revision that includes [hardware configuration support](https://github.com/enactic/openarm_description/pull/155).

## Quick Start

Launch the OpenArm with v2.0 configuration and fake hardware:

```bash
ros2 launch openarm_bringup openarm.bimanual.launch.py
```

Launch the OpenArm with v1.0 configuration and real hardware:

```bash
ros2 launch openarm_bringup openarm.bimanual.launch.py arm_type:=v10 use_fake_hardware:=false
```

## Launch Files

- `openarm_bringup/openarm.bimanual.launch.py` starts the dual-arm system.
- `openarm_bimanual_moveit_config/demo.launch.py` adds MoveIt for the standard V1 and V2 bimanual presets.

## Hardware Backends

`hardware_type` selects the backend. When it is omitted, `use_fake_hardware:=true` selects `mock` and `use_fake_hardware:=false` selects `real`.

| Backend | Behavior |
| --- | --- |
| `mock` | Uses `mock_components/GenericSystem` with the standard V1 or V2 configuration. |
| `real` | Uses OpenArm CAN hardware. The default path uses the systems from `openarm_description`. |
| `mujoco` | Runs the V2 bimanual simulation inside `mujoco_ros2_control` and uses simulation time. |
| `external` | Publishes the model and starts optional RViz. Supply joint states from an external process. The MoveIt demo also starts `move_group`. |

For MuJoCo on Jazzy, install `ros-jazzy-mujoco-ros2-control`. Run the V2 MoveIt demo with the pedestal scene from [openarm_mujoco](https://github.com/enactic/openarm_mujoco):

```bash
ros2 launch openarm_bimanual_moveit_config demo.launch.py \
  robot_preset:=v2/default_bimanual hardware_type:=mujoco \
  mujoco_model:=/path/to/openarm_mujoco/v2/pedestal/pedestal.xml \
  mujoco_headless:=true use_rviz:=false
```

Omit `mujoco_model` to use the default pedestal scene if `openarm_mujoco` and its `mujoco` Python dependency are importable in the launch environment. Set `use_rviz:=true` to plan and execute from RViz. `mujoco_headless` controls the MuJoCo viewer independently.

## Key Parameters

| Parameter | Purpose |
| --- | --- |
| `robot_preset` | Selects `v1/default_bimanual` or `v2/default_bimanual`. Defaults to the standard bimanual preset for `arm_type`. Bringup also accepts custom presets with a hardware file containing `controllers`, or with `hardware_type:=external`. |
| `arm_type` | Selects the default V1 or V2 preset, for example `v10` or `v20`. Defaults to V2. |
| `hardware_type` | Selects the backend and takes precedence over `use_fake_hardware`. |
| `use_fake_hardware` | Selects the default backend when `hardware_type` is omitted. Defaults to `true`. |
| `hardware_config` | Path to a YAML file with hardware systems and optional controller definitions. |
| `left_can_interface`, `right_can_interface`, `can_fd` | CAN settings for the default real path. Defaults are `can1`, `can0`, and `true`. |
| `mujoco_model`, `mujoco_headless` | Scene path and viewer switch for the built-in MuJoCo configuration. |
| `robot_controller`, `controllers_file` | Startup selection and ROS controller parameters for the legacy controller configuration. The default arm controller is `joint_trajectory_controller`. |
| `arm_prefix` | ROS namespace for the robot's nodes and topics, for example `leader`. Defaults to the root namespace. |
| `use_rviz` | Starts RViz. Defaults to `true`. |

## Hardware and Controller Configuration

An explicit `hardware_config` replaces the preset's `systems`. Put real CAN parameters and MuJoCo `mujoco_model`, `initial_keyframe` and `headless` in the relevant system's `params`. The corresponding launch arguments apply when the backend uses its built-in configuration.

Add `controllers` to select which controllers start and their `initial_state`. A controller can select component-local joint keys and its own optional `idx` order. `controller_manager` holds manager parameters such as `update_rate`. Files that define only `systems` continue to use `controllers_file` and `robot_controller`.

This installed [V2 mock example](config/hardware/openarm_v2.0/mock_teleop.yaml) starts the position forward controllers active and loads the trajectory controllers inactive. `moveit: true` adds a trajectory controller to MoveIt's action mapping. Activate it before executing through MoveIt.

```bash
config="$(ros2 pkg prefix --share openarm_bringup)/config/hardware/openarm_v2.0/mock_teleop.yaml"
ros2 launch openarm_bimanual_moveit_config demo.launch.py \
  robot_preset:=v2/default_bimanual hardware_type:=mock hardware_config:="$config"
```

```bash
ros2 control switch_controllers --strict \
  --deactivate left_forward_position_controller right_forward_position_controller \
  --activate left_joint_trajectory_controller right_joint_trajectory_controller
```

### Explicit OpenArm Motor Bindings

To bind joints explicitly in an `OpenArmHW` system, list `motor_id` values in each component's `joint_params`, in the same order as `joints`. Use unique IDs from the driver's motor table. For a system with `hand: true`, mark the single active gripper joint with `motor_role: [gripper]`. The driver routes that motor through the gripper controls and uses its existing CAN ID pair and motor type. This example uses the standard ID assignment under `systems.<system>.components` in a V2 configuration:

```yaml
primary_arm:
  joints: [joint1, joint2, joint3, joint4, joint5, joint6, joint7]
  joint_params:
    motor_id: [1, 2, 3, 4, 5, 6, 7]
primary_arm_end_effector:
  joints: [joint1]
  joint_params:
    motor_id: [8]
    motor_role: [gripper]
```

Use `joint2` for the default V1 parallel gripper. `motor_role` identifies the gripper independently of its generated name. Each `joint_params` list has one entry per listed joint. A `null` entry omits that parameter on that joint. When the system omits the explicit motor fields, the driver uses its standard joint mapping.

The legacy gain parameters `kp1`–`kp7` and `kd1`–`kd7` apply to motor IDs `1`–`7`. `kp_hand` and `kd_hand` apply to ID `8`. Joint-level `kp` and `kd` override the corresponding motor defaults individually.
