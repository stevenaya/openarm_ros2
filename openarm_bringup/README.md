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

`hardware_type` accepts an installed profile name or a YAML path. A name such as `mock_teleop` loads `config/hardware/<version>/mock_teleop.yaml` from `openarm_bringup`. Pass `./my_robot.yaml` or an absolute path for your own file. When the selector is omitted, `use_fake_hardware:=true` selects `mock` and `use_fake_hardware:=false` selects `real`.

| Backend | Behavior |
| --- | --- |
| `mock` | Uses `mock_components/GenericSystem` with the standard V1 or V2 configuration. |
| `real` | Loads the matching V1 or V2 `real.yaml`, with explicit motor bindings and the component gain profiles. |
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
| `hardware_type` | Installed profile name, custom YAML path, or `external` mode. Takes precedence over `use_fake_hardware`. |
| `use_fake_hardware` | Selects the default backend when `hardware_type` is omitted. Defaults to `true`. |
| `left_can_interface`, `right_can_interface`, `can_fd` | Override the built-in `real` profile per key. Its effective defaults are `can1`, `can0`, and `true`. Explicit YAML paths use their own CAN settings. |
| `mujoco_model`, `mujoco_headless` | Scene and viewer defaults for the official MuJoCo hardware plugin when the profile omits the corresponding system parameters. |
| `robot_controller`, `controllers_file` | Startup selection and ROS controller parameters for the legacy controller configuration. The default arm controller is `joint_trajectory_controller`. |
| `arm_prefix` | ROS namespace for the robot's nodes and topics, for example `leader`. Defaults to the root namespace. |
| `use_rviz` | Starts RViz. Defaults to `true`. |

## Hardware and Controller Configuration

Selecting a hardware YAML replaces the robot preset's `systems`. Put CAN device settings in the system's `params`. Bringup passes the selected configuration to the description's `hardware_config` Xacro argument internally. For example:

```bash
ros2 launch openarm_bringup openarm.bimanual.launch.py hardware_type:=/path/to/my_robot.yaml
```

The optional top-level `runtime` chooses the process that hosts the controllers. It defaults to `ros2_control`, which starts the standard controller manager and loads the hardware plugin declared by each system, including third-party plugins. Set `runtime: mujoco` for a profile that needs the MuJoCo control node and simulation time. The [V2 MuJoCo profile](config/hardware/openarm_v2.0/mujoco.yaml) shows the separate runtime and plugin settings. An explicit `mujoco_model` or `headless` in the system's `params` takes precedence over the launch default.

Add `controllers` to select which controllers start and their `initial_state`. A controller can select component-local joint keys and its own optional `idx` order. `controller_manager` holds manager parameters such as `update_rate`. Files that define only `systems` continue to use `controllers_file` and `robot_controller`.

This installed [V2 mock example](config/hardware/openarm_v2.0/mock_teleop.yaml) starts the position forward controllers active and loads the trajectory controllers inactive. `moveit: true` adds a trajectory controller to MoveIt's action mapping. Activate it before executing through MoveIt.

```bash
ros2 launch openarm_bimanual_moveit_config demo.launch.py \
  robot_preset:=v2/default_bimanual hardware_type:=mock_teleop
```

```bash
ros2 control switch_controllers --strict \
  --deactivate left_forward_position_controller right_forward_position_controller \
  --activate left_joint_trajectory_controller right_joint_trajectory_controller
```

### Explicit OpenArm Motor Bindings

To bind joints in an `OpenArmHW` system, list `motor_id` values in each component's `joint_params`, in the same order as `joints`. Use unique IDs from the driver's motor table. For `ee_type: parallel_link` or `ee_type: pinch_gripper`, mark the single active gripper joint with `motor_role: [gripper]`. The driver routes that motor through the gripper controls and uses its existing CAN ID pair and motor type. This example uses the standard ID assignment under `systems.<system>.components` in a V2 configuration:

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

Use `ee_type: null` for an arm-only system. Use `joint2` for the default V1 parallel gripper. `motor_role` identifies the gripper independently of its generated name. Each `joint_params` list has one entry per listed joint. A `null` entry omits that parameter on that joint. Every OpenArmHW joint requires a motor ID.

Set gains with the component's `control_gains` profile or with per-joint `kp` and `kd`. An omitted gain uses the bound motor's driver default. Migrate system-level `kp1`–`kp7`, `kd1`–`kd7`, `kp_hand` and `kd_hand` to the corresponding joint parameters before upgrading. Direct Xacro consumers need a description revision that emits these bindings.
