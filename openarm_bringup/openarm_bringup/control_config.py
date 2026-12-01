# Copyright 2026 Enactic, Inc.
# SPDX-License-Identifier: Apache-2.0
"""Translate shared hardware/controller configuration into ROS parameters."""

import xml.etree.ElementTree as ET

FORWARD_TYPES = {
    "forward_command_controller/ForwardCommandController": None,
    "position_controllers/JointGroupPositionController": "position",
    "velocity_controllers/JointGroupVelocityController": "velocity",
    "effort_controllers/JointGroupEffortController": "effort",
}
TRAJECTORY_TYPE = "joint_trajectory_controller/JointTrajectoryController"


def ordered_joints(components, owner):
    """Return (idx, component, joint) in the configured interface order."""
    indexed = any("idx" in selection for selection in components.values())
    bindings = []
    for component, selection in components.items():
        joints = selection.get("joints")
        if not isinstance(joints, list) or not all(isinstance(joint, str) for joint in joints):
            raise ValueError(
                f"{owner}: {component} must declare a joints list")
        indices = selection.get("idx") if indexed else [None] * len(joints)
        if (not isinstance(indices, list) or len(indices) != len(joints)
                or (indexed and any(type(idx) is not int or idx < 0 for idx in indices))):
            raise ValueError(
                f"{owner}: {component} requires one non-negative idx per listed joint")
        bindings.extend(zip(indices, [component] * len(joints), joints))
    if indexed:
        if len({idx for idx, _, _ in bindings}) != len(bindings):
            raise ValueError(f"{owner}: duplicate idx values")
        bindings.sort(key=lambda binding: binding[0])
    return bindings


def resolve_hardware_joints(config, preset, robot):
    """Pair the system's local keys with Xacro's ordered, fully named joints."""
    enabled = {key for key in preset["robot"]
               ["components"] if preset[key]["enabled"]}
    urdf_systems = {system.get(
        "name"): system for system in robot.findall("ros2_control")}
    resolved = {}
    interfaces = {}
    for name, system in config["systems"].items():
        components = {key: selection for key,
                      selection in system["components"].items() if key in enabled}
        bindings = ordered_joints(components, f"System {name}")
        if not bindings:
            continue
        emitted = urdf_systems[name].findall("joint")
        if len(bindings) != len(emitted):
            raise ValueError(
                f"System {name}: joint count differs from the generated URDF")
        for (idx, component, key), element in zip(bindings, emitted):
            if idx is not None and element.findtext('param[@name="idx"]') != str(idx):
                raise ValueError(
                    f"System {name}: idx does not match the generated URDF")
            joint = element.get("name")
            resolved[component, key] = joint
            interfaces[joint] = {
                kind: {interface.get("name") for interface in element.findall(
                    f"{kind}_interface")}
                for kind in ("command", "state")
            }
    return resolved, interfaces


def controller_joints(name, config, resolved):
    """Resolve a controller's subset without reusing the system's idx values."""
    if "components" not in config:
        return config.get("joints", [])
    if "joints" in config:
        raise ValueError(f"Controller {name}: choose components or joints")
    selection = config["components"]
    if not isinstance(selection, dict) or not all(isinstance(value, dict) for value in selection.values()):
        raise ValueError(f"Controller {name}: components must be a mapping")
    components = {}
    for component, binding in selection.items():
        joints = [key for part, key in resolved if part == component]
        if not joints:
            raise ValueError(
                f"Controller {name}: {component} has no hardware joints")
        components[component] = {"joints": joints, **binding}
    result = []
    for _, component, key in ordered_joints(components, f"Controller {name}"):
        if (component, key) not in resolved:
            raise ValueError(
                f"Controller {name}: {component}.{key} is not in the hardware systems")
        result.append(resolved[component, key])
    return result


def compile_controllers(config, preset, description):
    """Build native controller params, startup lists and MoveIt action mappings."""
    robot = ET.fromstring(description)
    resolved, interfaces = resolve_hardware_joints(config, preset, robot)
    declared = config["controllers"]
    if not isinstance(declared, dict):
        raise ValueError("controllers must be a mapping")
    manager = dict(config.get("controller_manager", {}))
    ros_params = {"/**/controller_manager": {"ros__parameters": manager}}
    startup = {"active": [], "inactive": []}
    moveit_controllers = {"controller_names": []}
    for name, definition in declared.items():
        if (not isinstance(name, str) or not isinstance(definition, dict)
                or not isinstance(definition.get("type"), str) or not definition["type"]):
            raise ValueError(
                f"Controller {name}: a name and type are required")
        state = definition.get("initial_state", "active")
        if state not in startup:
            raise ValueError(
                f"Controller {name}: initial_state must be active or inactive")
        kind = definition["type"]
        manager[name] = {"type": kind}
        startup[state].append(name)
        parameters = {key: value for key, value in definition.items()
                      if key not in {"type", "components", "initial_state", "moveit"}}
        joints = controller_joints(name, definition, resolved)
        if (not isinstance(joints, list) or not all(isinstance(joint, str) for joint in joints)
                or len(joints) != len(set(joints))):
            raise ValueError(
                f"Controller {name}: joints must be a list of unique names")
        if joints:
            parameters["joints"] = joints
        if (kind in FORWARD_TYPES or kind == TRAJECTORY_TYPE) and not joints:
            raise ValueError(f"Controller {name}: no hardware joints selected")
        command_interfaces = list(parameters.get("command_interfaces", []))
        if "interface_name" in parameters:
            command_interfaces.append(parameters["interface_name"])
        implicit_interface = FORWARD_TYPES.get(kind)
        if implicit_interface:
            command_interfaces.append(implicit_interface)
        required_interfaces = {
            "command": command_interfaces,
            "state": parameters.get("state_interfaces", []),
        }
        for joint in joints:
            if joint not in interfaces:
                raise ValueError(
                    f"Controller {name}: {joint} is not in the hardware systems")
            for direction, required in required_interfaces.items():
                for interface in required:
                    if interface not in interfaces[joint][direction]:
                        raise ValueError(
                            f"Controller {name}: missing {direction} interface {joint}/{interface}")
        if parameters:
            ros_params[f"/**/{name}"] = {"ros__parameters": parameters}

        if definition.get("moveit", False):
            if kind != TRAJECTORY_TYPE:
                raise ValueError(
                    f"Controller {name}: moveit requires a JointTrajectoryController")
            moveit_controllers["controller_names"].append(name)
            moveit_controllers[name] = {
                "type": "FollowJointTrajectory",
                "action_ns": "follow_joint_trajectory",
                "joints": joints,
                "default": True,
            }
    moveit_params = {
        "moveit_manage_controllers": False,
        "moveit_controller_manager": "moveit_simple_controller_manager/MoveItSimpleControllerManager",
        "moveit_simple_controller_manager": moveit_controllers,
    }
    return ros_params, startup, moveit_params
