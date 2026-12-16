#!/usr/bin/env python3
"""Launch ReBot B601-RS tabletop jasmine plucking simulation (Gazebo Harmonic + MoveIt 2 + D435i/D405 + RViz2)."""

import os
from importlib.machinery import SourceFileLoader
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from moveit_configs_utils import MoveItConfigsBuilder


def _find_workspace_root() -> Path:
    here = Path(__file__).resolve()
    for parent in here.parents:
        if (parent / "models" / "jasmine_plant").is_dir() and (parent / "pluckatron_rebot").is_dir():
            return parent
    return Path("/home/akszayan/Pluckatron_ws")


def _launch_setup(context, *args, **kwargs):
    del args, kwargs

    ws_root = _find_workspace_root()
    pkg_sim = get_package_share_directory("pluckatron_rebot_sim")
    pkg_bringup = get_package_share_directory("rebotarm_bringup")
    pkg_ros_gz_sim = get_package_share_directory("ros_gz_sim")

    world_path = LaunchConfiguration("world").perform(context)
    bridge_cfg = LaunchConfiguration("bridge_config").perform(context)
    gz_partition = LaunchConfiguration("gz_partition").perform(context).strip()
    headless = LaunchConfiguration("headless").perform(context).strip().lower() == "true"
    use_moveit = LaunchConfiguration("use_moveit").perform(context).strip().lower() == "true"
    use_rviz = LaunchConfiguration("use_rviz").perform(context).strip().lower() == "true"
    use_targets = LaunchConfiguration("use_targets").perform(context).strip().lower() == "true"
    use_plucker = LaunchConfiguration("use_plucker").perform(context).strip().lower() == "true"
    auto_pluck = LaunchConfiguration("auto_pluck").perform(context).strip().lower() == "true"

    models_path = str(ws_root / "models")
    worlds_path = str(ws_root / "pluckatron_rebot" / "gazebo" / "worlds")
    plugin_path = str(ws_root / "install" / "jasmine_gz_plugins" / "lib")

    res_parts = [
        os.path.dirname(pkg_bringup),
        os.path.dirname(pkg_sim),
        models_path,
        worlds_path,
    ]
    gz_res_env = os.environ.get("GZ_SIM_RESOURCE_PATH", "")
    if gz_res_env:
        res_parts.append(gz_res_env)
    new_gz_res = ":".join(res_parts)

    gz_plug_env = os.environ.get("GZ_SIM_SYSTEM_PLUGIN_PATH", "")
    new_gz_plug = f"{plugin_path}:{gz_plug_env}" if gz_plug_env else plugin_path

    xacro_file = os.path.join(pkg_sim, "urdf", "rebot_b601_rs_pluckatron.urdf.xacro")
    controllers_file = os.path.join(pkg_sim, "config", "gz_ros2_controllers.yaml")
    initial_positions_file = os.path.join(pkg_sim, "config", "initial_positions.yaml")

    robot_description_content = ParameterValue(
        Command([
            FindExecutable(name="xacro"),
            " ",
            xacro_file,
            " controllers_file:=",
            controllers_file,
            " initial_positions_file:=",
            initial_positions_file,
        ]),
        value_type=str,
    )
    robot_description = {"robot_description": robot_description_content}
    sim_time = {"use_sim_time": True}

    gz_args = f"-r -s {world_path}" if headless else f"-r {world_path}"
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_ros_gz_sim, "launch", "gz_sim.launch.py")),
        launch_arguments={"gz_args": gz_args}.items(),
    )

    rsp_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[robot_description, sim_time],
    )

    spawn_robot = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=[
            "-topic", "robot_description",
            "-name", "rebot_arm_rs",
            "-allow_renaming", "false",
        ],
        output="screen",
    )

    # Static TF aligning world -> global D435i rig (matches pose in jasmine_rebot_world.sdf)
    tf_global_cam = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="world_to_global_cam_tf",
        arguments=["--x", "-0.34", "--y", "-0.86", "--z", "1.88",
                   "--yaw", "1.19", "--pitch", "0.72", "--roll", "0.0",
                   "--frame-id", "world", "--child-frame-id", "global_camera_link"],
        parameters=[sim_time],
    )
    tf_global_opt = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="global_cam_to_optical_tf",
        arguments=["--x", "0.0", "--y", "0.0", "--z", "0.0",
                   "--yaw", "-1.5708", "--pitch", "0.0", "--roll", "-1.5708",
                   "--frame-id", "global_camera_link", "--child-frame-id", "global_camera_color_optical_frame"],
        parameters=[sim_time],
    )

    clock_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="rebot_clock_bridge",
        arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"],
        parameters=[{"use_sim_time": False}],
        output="screen",
    )
    sensor_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="rebot_jasmine_gz_bridge",
        parameters=[{"config_file": bridge_cfg, "use_sim_time": False}],
        output="screen",
    )

    load_jsb = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager", "--switch-timeout", "15.0"],
        output="screen",
    )
    load_arm_ctrl = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["rebotarm_controller", "--controller-manager", "/controller_manager", "--switch-timeout", "15.0"],
        output="screen",
    )
    load_gripper_ctrl = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["gripper_controller", "--controller-manager", "/controller_manager", "--switch-timeout", "15.0"],
        output="screen",
    )

    spawn_jsb_after_robot = RegisterEventHandler(
        OnProcessExit(target_action=spawn_robot, on_exit=[TimerAction(period=3.0, actions=[load_jsb])])
    )
    spawn_ctrls_after_jsb = RegisterEventHandler(
        OnProcessExit(target_action=load_jsb, on_exit=[load_arm_ctrl, load_gripper_ctrl])
    )

    actions = [
        SetEnvironmentVariable("GZ_PARTITION", gz_partition),
        SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH", new_gz_res),
        SetEnvironmentVariable("GZ_SIM_SYSTEM_PLUGIN_PATH", new_gz_plug),
        SetEnvironmentVariable("SDF_PATH", models_path),
        SetEnvironmentVariable("FASTDDS_BUILTIN_TRANSPORTS", "UDPv4"),
        gz_sim,
        rsp_node,
        tf_global_cam,
        tf_global_opt,
        clock_bridge,
        sensor_bridge,
        spawn_robot,
        spawn_jsb_after_robot,
        spawn_ctrls_after_jsb,
    ]

    if not headless:
        focus_gui_cam = ExecuteProcess(
            cmd=[
                "gz", "service", "-s", "/gui/move_to/pose",
                "--reqtype", "gz.msgs.GUICamera",
                "--reptype", "gz.msgs.Boolean",
                "--timeout", "5000",
                "--req",
                "pose: {position: {x: 0.92, y: -0.68, z: 1.48}, orientation: {x: -0.145, y: 0.145, z: 0.855, w: 0.476}}",
            ],
            output="screen",
        )
        actions.append(TimerAction(period=6.0, actions=[focus_gui_cam]))

    if use_targets:
        targets_node = Node(
            package="pluckatron_rebot_sim",
            executable="rebot_jasmine_targets.py",
            name="rebot_jasmine_targets",
            output="screen",
            parameters=[{"use_sim_time": False}],
        )
        actions.append(TimerAction(period=4.0, actions=[targets_node]))

    if use_moveit:
        moveit_config = (
            MoveItConfigsBuilder("ReBot_Arm_RS", package_name="pluckatron_rebot_sim")
            .robot_description(
                file_path="urdf/rebot_b601_rs_pluckatron.urdf.xacro",
                mappings={
                    "controllers_file": controllers_file,
                    "initial_positions_file": initial_positions_file,
                },
            )
            .robot_description_semantic(file_path="config/rebot_b601_rs.srdf")
            .robot_description_kinematics(file_path="config/kinematics.yaml")
            .joint_limits(file_path="config/joint_limits.yaml")
            .trajectory_execution(file_path="config/moveit_controllers.yaml")
            .planning_scene_monitor(
                publish_robot_description=True,
                publish_robot_description_semantic=True,
            )
            .planning_pipelines(pipelines=["ompl"])
            .to_moveit_configs()
        )

        # Apply shared Jazzy RViz multi-visual compatibility helper from rebotarm_bringup
        compat_path = os.path.join(pkg_bringup, "launch", "rviz_urdf_compat.py")
        compat = SourceFileLoader("rviz_urdf_compat", compat_path).load_module()
        moveit_config.robot_description["robot_description"] = compat.make_rviz_compatible(
            moveit_config.robot_description["robot_description"]
        )

        moveit_params = moveit_config.to_dict()
        moveit_params.setdefault("ompl", {})["planning_plugin"] = "ompl_interface/OMPLPlanner"
        moveit_params["use_sim_time"] = True

        move_group_node = Node(
            package="moveit_ros_move_group",
            executable="move_group",
            output="screen",
            parameters=[moveit_params],
        )
        rviz_config = os.path.join(pkg_sim, "rviz", "rebot_jasmine_sim.rviz")
        rviz_node = Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            output="screen",
            arguments=["-d", rviz_config],
            additional_env={"QT_QPA_PLATFORM": "xcb"},
            condition=IfCondition(LaunchConfiguration("use_rviz")),
            parameters=[moveit_params],
        )

        start_moveit_after_ctrl = RegisterEventHandler(
            OnProcessExit(
                target_action=load_arm_ctrl,
                on_exit=[move_group_node] + ([rviz_node] if use_rviz else []),
            )
        )
        actions.append(start_moveit_after_ctrl)

        if use_plucker and use_targets:
            plucker_node = Node(
                package="pluckatron_rebot_sim",
                executable="pluck_bud_moveit.py",
                name="rebot_moveit_bud_plucker",
                output="screen",
                parameters=[{"use_sim_time": True, "auto_run": auto_pluck}],
            )
            actions.append(TimerAction(period=9.0, actions=[plucker_node]))

    return actions


def generate_launch_description() -> LaunchDescription:
    ws_root = _find_workspace_root()
    return LaunchDescription([
        DeclareLaunchArgument(
            "world",
            default_value=str(ws_root / "pluckatron_rebot" / "gazebo" / "worlds" / "jasmine_rebot_world.sdf"),
            description="Path to Gazebo Harmonic world file",
        ),
        DeclareLaunchArgument(
            "bridge_config",
            default_value=str(ws_root / "pluckatron_rebot" / "gazebo" / "config" / "jasmine_rebot_bridge.yaml"),
            description="Path to ros_gz_bridge YAML config",
        ),
        DeclareLaunchArgument("gz_partition", default_value="pluckatron_rebot_sim", description="Isolated Gazebo transport partition"),
        DeclareLaunchArgument("headless", default_value="false", description="Run Gazebo server headless (-s)"),
        DeclareLaunchArgument("use_moveit", default_value="true", description="Launch MoveIt 2 move_group"),
        DeclareLaunchArgument("use_rviz", default_value="true", description="Launch RViz2 when use_moveit is true"),
        DeclareLaunchArgument("use_targets", default_value="true", description="Launch rebot_jasmine_targets node"),
        DeclareLaunchArgument("use_plucker", default_value="true", description="Launch MoveIt bud-plucking node"),
        DeclareLaunchArgument("auto_pluck", default_value="false", description="Automatically pluck buds once ready"),
        OpaqueFunction(function=_launch_setup),
    ])
