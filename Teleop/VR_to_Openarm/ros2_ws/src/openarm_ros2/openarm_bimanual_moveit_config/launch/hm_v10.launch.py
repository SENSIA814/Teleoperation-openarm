# Licensed under the Apache License, Version 2.0 (the "License").
# Adapted from the OpenArm bimanual MoveIt demo, Copyright 2025 Enactic, Inc.

"""OpenArm V1.0 HM hardware and MoveIt. Only execute mode accepts trajectories."""

import math
import os
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler, Shutdown
from launch.event_handlers import OnProcessExit, OnProcessIO
from launch.logging import launch_config
from launch.substitutions import LaunchConfiguration, TextSubstitution
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder

DESCRIPTION = Path(get_package_share_directory("openarm_description"))
MODEL = DESCRIPTION / "assets/robot/openarm_v1.0"
MOVEIT = "openarm_bimanual_moveit_config"
CONFIG = "config/openarm_v1.0"
ARM_CONTROLLER = "both_arms_joint_trajectory_controller"
MODES = ("read_only", "zero_torque", "hold", "teach", "execute")
SIDES = ("left", "right")
ARM_JOINTS = [f"openarm_{side}_joint{i}" for side in SIDES for i in range(1, 8)]
# Per-joint planning ceilings at 100%. Both planning clients start at 40% / 50%.
HM_LIMITS = {"velocity": 1.0, "acceleration": 1.0}
HM_SCALING = {"velocity": 0.4, "acceleration": 0.5}

sys.path.insert(0, str(DESCRIPTION / "launch"))
import openarm_common  # noqa: E402


def _hm_description(context, mode, gains):
    # Expand only the mock path. Replace both systems before publishing any URDF.
    description = openarm_common.generate_robot_description(
        context, *(TextSubstitution(text=s) for s in
                   ("openarm_description", "v10", "true", "can0", "can1", "false"))
    )
    robot = ET.fromstring(description)
    systems = robot.findall("ros2_control")
    if len(systems) != 2 or any(
        s.findtext("hardware/plugin") != "mock_components/GenericSystem" for s in systems
    ):
        raise ValueError("Expected two V1.0 mock systems before installing the HM plugin")
    control = ET.Element("ros2_control", name="openarm_hm_bimanual", type="system")
    hardware = ET.SubElement(control, "hardware")
    ET.SubElement(hardware, "plugin").text = "openarm_hardware/OpenArmHM"

    def param(name, value):
        ET.SubElement(hardware, "param", name=name).text = str(value)

    param("mode", mode)
    param("confirm", LaunchConfiguration("confirm").perform(context))
    raw_scale = LaunchConfiguration("gravity_scale", default="auto").perform(context)
    default_scale = 1.0 if mode == "teach" else 0.0
    scale = default_scale if raw_scale == "auto" else float(raw_scale)
    if (not 0.0 <= scale <= 1.0 or (mode == "teach" and scale == 0.0)
            or (scale != 0.0 and mode in ("read_only", "zero_torque"))):
        raise ValueError("HM gravity_scale must be 0..1, positive in teach, zero in read_only/zero_torque")
    param("gravity_scale", scale)
    param("left_can_interface", "can1")
    param("right_can_interface", "can0")
    param("reference_speed", HM_LIMITS["velocity"])
    for i in range(1, 8):
        for key, maximum in (("kp", 500.0), ("kd", 5.0)):
            value = float(gains[f"joint{i}"][key])
            if not 0.0 < value <= maximum:
                raise ValueError(f"Invalid HM gain {key}{i}: {value}")
            param(f"{key}{i}", value)

    for side, system in zip(SIDES, systems):
        joints = [n for n in ARM_JOINTS if n.startswith(f"openarm_{side}_")]
        joints.append(f"openarm_{side}_finger_joint1")
        if [j.get("name") for j in system.findall("joint")] != joints:
            raise ValueError(f"Unexpected V1.0 {side} joint names or order")
        for i, name in enumerate(joints, start=1):
            joint = ET.SubElement(control, "joint", name=name)
            if name in ARM_JOINTS:
                # J1 and J2 have different offsets on the left and right.
                limit = robot.find(f"./joint[@name='{name}']/limit")
                lower, upper = float(limit.attrib["lower"]), float(limit.attrib["upper"])
                if not math.isfinite(lower) or not math.isfinite(upper) or lower >= upper:
                    raise ValueError(f"Invalid V1.0 joint limits for {name}")
                param(f"{side}_lower{i}", lower)
                param(f"{side}_upper{i}", upper)
                if mode != "teach":
                    ET.SubElement(joint, "command_interface", name="position")
            for interface in ("position", "velocity", "effort"):
                ET.SubElement(joint, "state_interface", name=interface)
        robot.remove(system)
    robot.append(control)
    return ET.tostring(robot, encoding="unicode")


def _moveit_params(description, execute):
    # Defer the builder's default xacro lookup and provide the exact same HM
    # description as robot_state_publisher, without a second xacro expansion.
    config = (
        MoveItConfigsBuilder("openarm", package_name=MOVEIT)
        .robot_description(
            file_path=str(MODEL / "urdf/openarm_v10.urdf.xacro"),
            mappings={"use_fake_hardware": TextSubstitution(text="true")},
        )
        .robot_description_semantic(file_path=f"{CONFIG}/openarm_bimanual.srdf")
        .robot_description_kinematics(file_path=f"{CONFIG}/kinematics.yaml")
        .joint_limits(file_path=f"{CONFIG}/joint_limits.yaml")
        .trajectory_execution(
            file_path=f"{CONFIG}/moveit_controllers.yaml", moveit_manage_controllers=False
        )
        .planning_pipelines(pipelines=["ompl"], default_planning_pipeline="ompl")
        .pilz_cartesian_limits(file_path=f"{CONFIG}/pilz_cartesian_limits.yaml")
        .to_moveit_configs()
    )
    config.robot_description = {"robot_description": description}
    params = config.to_dict()
    # These limits apply only to HM motion plans. Keep stricter configured limits.
    planning = params["robot_description_planning"]
    for field, factor in HM_SCALING.items():
        planning[f"default_{field}_scaling_factor"] = factor
    limits = planning["joint_limits"]
    for name in ARM_JOINTS:
        joint = limits[name]
        for field, ceiling in HM_LIMITS.items():
            enabled = f"has_{field}_limits"
            maximum = f"max_{field}"
            value = float(joint[maximum]) if joint.get(enabled) else ceiling
            if not math.isfinite(value) or value <= 0:
                raise ValueError(f"Invalid {maximum} for {name}")
            joint[enabled] = True
            joint[maximum] = min(value, ceiling)
    params["allow_trajectory_execution"] = execute
    # MoveIt Humble initializes the controller plugin even for plan-only
    # sessions. Only execute starts the actual ros2_control trajectory server.
    arm = params["moveit_simple_controller_manager"][ARM_CONTROLLER]
    if (arm["joints"] != ARM_JOINTS or arm["type"] != "FollowJointTrajectory"
            or arm["action_ns"] != "follow_joint_trajectory"):
        raise ValueError("HM execution requires the V1.0 14-joint arm trajectory action")
    params["moveit_simple_controller_manager"] = {
        "controller_names": [ARM_CONTROLLER], ARM_CONTROLLER: arm,
    }
    return params


def _hm_rviz_config():
    # RViz persists its own scaling factors and sends them with each request.
    # Generate a per-run copy to leave the shared DM/simulation file untouched.
    source = Path(get_package_share_directory(MOVEIT)) / CONFIG / "moveit.rviz"
    config = yaml.safe_load(source.read_text(encoding="utf-8"))
    displays = config["Visualization Manager"]["Displays"]
    motion = next(d for d in displays if d["Class"] == "moveit_rviz_plugin/MotionPlanning")
    for field, factor in HM_SCALING.items():
        motion[f"{field.capitalize()}_Scaling_Factor"] = factor
    path = Path(launch_config.log_dir) / "hm_moveit.rviz"
    path.write_text(yaml.safe_dump(config, sort_keys=False), encoding="utf-8")
    return path


def _on_exit(event, context):
    if not context.is_shutdown:
        return [Shutdown(reason=f"{event.process_name} exited with code {event.returncode}")]


def _on_spawner_exit(event, context):
    if event.returncode != 0:
        return _on_exit(event, context)


def _hm_fault(event, execute):
    # Humble can leave JTC running against stale state after a system error.
    # The driver stops both arms independently before emitting this marker.
    if b"HM_DRIVER_STOPPED:" not in event.text:
        return None
    shutdown = Shutdown(reason="HM driver fault, ending the current trajectory session")
    if not execute:
        return [shutdown]
    # Allow MoveIt to receive cancellation before its action server disappears.
    # Shutdown is bounded even if the controller never came online.
    return [ExecuteProcess(
        cmd=["timeout", "-k", "1", "2", "ros2", "service", "call",
             f"/{ARM_CONTROLLER}/follow_joint_trajectory/_action/cancel_goal",
             "action_msgs/srv/CancelGoal", "{}"],
        output="log", on_exit=[shutdown],
    )]


def _nodes(context):
    mode = LaunchConfiguration("mode").perform(context)
    if mode not in MODES:
        raise ValueError(f"Unknown HM mode: {mode}")
    if mode != "read_only" and LaunchConfiguration("confirm").perform(context) != "true":
        raise ValueError(f"HM mode {mode} requires explicit confirm:=true")
    with (MODEL / "config/arm/hm_control_gains.yaml").open(encoding="utf-8") as stream:
        description = _hm_description(context, mode, yaml.safe_load(stream))
    return _actions(description, mode == "execute", LaunchConfiguration("rviz").perform(context) == "true")


def _actions(description, execute, show_rviz):
    params = _moveit_params(description, execute)
    controllers = Path(get_package_share_directory("openarm_bringup")) / (
        "config/controllers/openarm_bimanual_controllers.yaml"
    )
    # Avoid consuming an unrelated demo's latched robot_description.
    topic = "/openarm_hm/robot_description"
    # On this Humble build unloading the controller plugin before rclcpp
    # destroys its callback group crashes move_group on SIGINT. Pin it only
    # in that process, preserving any existing loader environment.
    preload = " ".join(filter(None, [os.getenv("LD_PRELOAD"), "libmoveit_simple_controller_manager.so"]))
    manager = Node(package="controller_manager", executable="ros2_control_node",
                   parameters=[str(controllers)], remappings=[("~/robot_description", topic)],
                   output="both")
    required = [
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": description}],
             remappings=[("robot_description", topic)], output="screen"),
        manager,
        Node(package="moveit_ros_move_group", executable="move_group",
             additional_env={"LD_PRELOAD": preload},
             parameters=[params], remappings=[("robot_description", topic)], output="screen"),
    ]
    if show_rviz:
        rviz = _hm_rviz_config()
        required.append(Node(package="rviz2", executable="rviz2", name="rviz2",
                             arguments=["-d", str(rviz)], parameters=[params],
                             remappings=[("robot_description", topic)], output="log"))

    names = ["joint_state_broadcaster"]
    if execute:
        names.append(ARM_CONTROLLER)
    spawner = Node(
        package="controller_manager", executable="spawner", output="screen",
        arguments=names + ["-c", "/controller_manager", "--controller-manager-timeout", "15"],
    )
    handlers = [
        RegisterEventHandler(OnProcessExit(target_action=n, on_exit=_on_exit)) for n in required
    ]
    def fault_handler(event):
        return _hm_fault(event, execute)

    handlers.append(RegisterEventHandler(
        OnProcessIO(target_action=manager, on_stdout=fault_handler, on_stderr=fault_handler)
    ))
    handlers.append(RegisterEventHandler(
        OnProcessExit(target_action=spawner, on_exit=_on_spawner_exit)
    ))
    return [*handlers, *required, spawner]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("mode", default_value="read_only", choices=list(MODES)),
        DeclareLaunchArgument("confirm", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("gravity_scale", default_value="auto",
                              description="V1.0 gravity fraction (0..1). Auto selects 1 in teach, 0 otherwise."),
        DeclareLaunchArgument("rviz", default_value="true", choices=["true", "false"]),
        OpaqueFunction(function=_nodes),
    ])
