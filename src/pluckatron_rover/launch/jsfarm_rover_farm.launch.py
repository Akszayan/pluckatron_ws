#!/usr/bin/env python3
"""Launch Pluckatron JSFarm Rover farm rover in the Pluckatron Jasmine Farm Gazebo environment."""

import os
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
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _find_workspace_root() -> Path:
    here = Path(__file__).resolve()
    for parent in here.parents:
        if (parent / "models" / "jasmine_plant").is_dir() and (parent / "simulation" / "worlds").is_dir():
            return parent
    return Path("/home/akszayan/Pluckatron_ws")


def _launch_setup(context, *args, **kwargs):
    del args, kwargs

    ws_root = _find_workspace_root()
    pkg_rover = get_package_share_directory("pluckatron_rover")
    pkg_ros_gz_sim = get_package_share_directory("ros_gz_sim")

    world_path = LaunchConfiguration("world").perform(context)
    gz_partition = LaunchConfiguration("gz_partition").perform(context).strip()
    headless = LaunchConfiguration("headless").perform(context).strip().lower() == "true"
    with_front_camera = LaunchConfiguration("with_front_camera").perform(context).strip().lower()
    spawn_x = LaunchConfiguration("x").perform(context)
    spawn_y = LaunchConfiguration("y").perform(context)
    spawn_z = LaunchConfiguration("z").perform(context)
    spawn_yaw = LaunchConfiguration("yaw").perform(context)

    models_path = ":".join([
        os.path.dirname(pkg_rover),
        str(ws_root / "models"),
        str(ws_root / "models" / "jasmine_field_plant"),
        str(ws_root / "models" / "vegetation"),
    ])
    worlds_path = str(ws_root / "simulation" / "worlds")
    plugin_path = str(ws_root / "install" / "jasmine_gz_plugins" / "lib")

    gz_res_env = os.environ.get("GZ_SIM_RESOURCE_PATH", "")
    new_gz_res = f"{models_path}:{worlds_path}:{gz_res_env}" if gz_res_env else f"{models_path}:{worlds_path}"
    gz_plug_env = os.environ.get("GZ_SIM_SYSTEM_PLUGIN_PATH", "")
    new_gz_plug = f"{plugin_path}:{gz_plug_env}" if gz_plug_env else plugin_path

    xacro_file = os.path.join(pkg_rover, "urdf", "jsfarm_rover.urdf.xacro")
    controllers_file = os.path.join(pkg_rover, "config", "diff_4wd.yaml")
    bridge_cfg = os.path.join(pkg_rover, "config", "rover_bridge.yaml")

    robot_description_content = ParameterValue(
        Command([
            FindExecutable(name="xacro"),
            " ",
            xacro_file,
            " is_sim:=true",
            " with_front_camera:=",
            with_front_camera,
            " gazebo_controllers:=",
            controllers_file,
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

    spawn_rover = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=[
            "-topic", "robot_description",
            "-name", "jsfarm_rover",
            "-allow_renaming", "false",
            "-x", spawn_x,
            "-y", spawn_y,
            "-z", spawn_z,
            "-Y", spawn_yaw,
        ],
        output="screen",
    )

    bridge_node = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="jsfarm_rover_gz_bridge",
        parameters=[{"config_file": bridge_cfg, "use_sim_time": False}],
        output="screen",
    )

    load_jsb = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager", "--switch-timeout", "15.0"],
        output="screen",
    )
    load_diff_ctrl = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["platform_velocity_controller", "--controller-manager", "/controller_manager", "--switch-timeout", "15.0"],
        output="screen",
    )

    spawn_jsb_after_rover = RegisterEventHandler(
        OnProcessExit(target_action=spawn_rover, on_exit=[TimerAction(period=3.0, actions=[load_jsb])])
    )
    spawn_diff_after_jsb = RegisterEventHandler(
        OnProcessExit(target_action=load_jsb, on_exit=[load_diff_ctrl])
    )

    cmd_vel_stamper = Node(
        package="pluckatron_rover",
        executable="cmd_vel_stamper.py",
        name="cmd_vel_stamper",
        parameters=[sim_time],
        output="screen",
    )

    actions = [
        SetEnvironmentVariable("GZ_PARTITION", gz_partition),
        SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH", new_gz_res),
        SetEnvironmentVariable("GZ_SIM_SYSTEM_PLUGIN_PATH", new_gz_plug),
        SetEnvironmentVariable("SDF_PATH", models_path),
        SetEnvironmentVariable("FASTDDS_BUILTIN_TRANSPORTS", "UDPv4"),
        gz_sim,
        rsp_node,
        bridge_node,
        spawn_rover,
        spawn_jsb_after_rover,
        spawn_diff_after_jsb,
        cmd_vel_stamper,
    ]

    if not headless:
        focus_gui_cam = ExecuteProcess(
            cmd=[
                "gz", "service", "-s", "/gui/move_to/pose",
                "--reqtype", "gz.msgs.GUICamera",
                "--reptype", "gz.msgs.Boolean",
                "--timeout", "5000",
                "--req",
                "pose: {position: {x: -5.1, y: -5.8, z: 2.9}, orientation: {x: -0.09, y: 0.16, z: 0.36, w: 0.914}}",
            ],
            output="screen",
        )
        actions.append(TimerAction(period=6.0, actions=[focus_gui_cam]))

    return actions


def generate_launch_description() -> LaunchDescription:
    ws_root = _find_workspace_root()
    return LaunchDescription([
        DeclareLaunchArgument(
            "world",
            default_value=str(ws_root / "simulation" / "worlds" / "jasmine_farm.sdf"),
            description="Path to Gazebo Harmonic world file",
        ),
        DeclareLaunchArgument("gz_partition", default_value="pluckatron_jsfarm_rover", description="Isolated Gazebo transport partition"),
        DeclareLaunchArgument("headless", default_value="false", description="Run Gazebo server headless (-s)"),
        DeclareLaunchArgument("with_front_camera", default_value="true", description="Attach front RealSense D435i to JSFarm Rover"),
        DeclareLaunchArgument("x", default_value="-2.58", description="Initial X coordinate centered in col 0<->1 corridor (m)"),
        DeclareLaunchArgument("y", default_value="-3.60", description="Initial Y coordinate on South headland facing corridor (m)"),
        DeclareLaunchArgument("z", default_value="0.22", description="Initial Z height above soil (m)"),
        DeclareLaunchArgument("yaw", default_value="1.5708", description="Initial yaw orientation facing +Y along column gap (rad)"),
        OpaqueFunction(function=_launch_setup),
    ])
