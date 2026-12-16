#!/usr/bin/env python3
"""Pre-launch procedural generator + Gazebo Harmonic launch for Pluckatron Jasmine Farm."""

import os
import subprocess
import sys
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


WS_ROOT = Path(__file__).resolve().parents[2]


def _launch_setup(context, *args, **kwargs):
    del args, kwargs

    cfg_path = Path(LaunchConfiguration("config").perform(context))
    world_out = Path(LaunchConfiguration("world_out").perform(context))
    rows = LaunchConfiguration("rows").perform(context).strip()
    cols = LaunchConfiguration("columns").perform(context).strip()
    seed = LaunchConfiguration("seed").perform(context).strip()
    headless = LaunchConfiguration("headless").perform(context).strip().lower() == "true"
    launch_bridge = LaunchConfiguration("launch_bridge").perform(context).strip().lower() == "true"
    launch_targets = LaunchConfiguration("launch_targets").perform(context).strip().lower() == "true"
    gz_partition = LaunchConfiguration("gz_partition").perform(context).strip()

    # 1. Pre-launch automatic procedural farm regeneration from YAML config
    gen_script = WS_ROOT / "simulation" / "scripts" / "generate_jasmine_farm.py"
    cmd = [sys.executable, str(gen_script), "--config", str(cfg_path), "--output-world", str(world_out)]
    if rows:
        cmd.extend(["--rows", rows])
    if cols:
        cmd.extend(["--cols", cols])
    if seed:
        cmd.extend(["--seed", seed])
    subprocess.run(cmd, check=True)

    models_path = ":".join([
        str(WS_ROOT / "models"),
        str(WS_ROOT / "models" / "jasmine_field_plant"),
        str(WS_ROOT / "models" / "vegetation"),
    ])
    worlds_path = str(WS_ROOT / "simulation" / "worlds")
    plugin_path = str(WS_ROOT / "install" / "jasmine_gz_plugins" / "lib")
    bridge_cfg = str(WS_ROOT / "simulation" / "config" / "jasmine_farm_bridge.yaml")

    gz_res_env = os.environ.get("GZ_SIM_RESOURCE_PATH", "")
    new_gz_res = f"{models_path}:{worlds_path}:{gz_res_env}" if gz_res_env else f"{models_path}:{worlds_path}"
    gz_plug_env = os.environ.get("GZ_SIM_SYSTEM_PLUGIN_PATH", "")
    new_gz_plug = f"{plugin_path}:{gz_plug_env}" if gz_plug_env else plugin_path

    ros_gz_sim_share = get_package_share_directory("ros_gz_sim")
    gz_args = f"-r -s {world_out}" if headless else f"-r {world_out}"

    actions = [
        SetEnvironmentVariable("GZ_PARTITION", gz_partition),
        SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH", new_gz_res),
        SetEnvironmentVariable("GZ_SIM_SYSTEM_PLUGIN_PATH", new_gz_plug),
        SetEnvironmentVariable("SDF_PATH", models_path),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(ros_gz_sim_share, "launch", "gz_sim.launch.py")),
            launch_arguments={"gz_args": gz_args}.items(),
        ),
    ]

    if not headless:
        focus_gui_cam = ExecuteProcess(
            cmd=[
                "gz", "service", "-s", "/gui/move_to/pose",
                "--reqtype", "gz.msgs.GUICamera",
                "--reptype", "gz.msgs.Boolean",
                "--timeout", "5000",
                "--req",
                "pose: {position: {x: -5.6, y: -5.4, z: 3.1}, orientation: {x: -0.075, y: 0.165, z: 0.375, w: 0.909}}",
            ],
            output="screen",
        )
        actions.append(TimerAction(period=6.0, actions=[focus_gui_cam]))

    if launch_bridge:
        actions.append(
            Node(
                package="ros_gz_bridge",
                executable="parameter_bridge",
                name="jasmine_farm_clock_bridge",
                arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"],
                parameters=[{"use_sim_time": False}],
                output="screen",
            )
        )
        actions.append(
            Node(
                package="ros_gz_bridge",
                executable="parameter_bridge",
                name="jasmine_farm_gz_bridge",
                parameters=[{"config_file": bridge_cfg, "use_sim_time": False}],
                output="screen",
            )
        )

    if launch_targets:
        actions.append(
            Node(
                executable=sys.executable,
                arguments=[str(WS_ROOT / "simulation" / "scripts" / "jasmine_farm_targets.py")],
                output="screen",
            )
        )

    return actions


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        DeclareLaunchArgument(
            "config",
            default_value=str(WS_ROOT / "simulation" / "config" / "jasmine_farm.yaml"),
            description="Central YAML configuration file for procedural jasmine farm generation",
        ),
        DeclareLaunchArgument(
            "world_out",
            default_value=str(WS_ROOT / "simulation" / "worlds" / "jasmine_farm.sdf"),
            description="Generated Gazebo SDF world output path",
        ),
        DeclareLaunchArgument("rows", default_value="", description="Optional override for farm.rows"),
        DeclareLaunchArgument("columns", default_value="", description="Optional override for farm.columns"),
        DeclareLaunchArgument("seed", default_value="", description="Optional override for random seed"),
        DeclareLaunchArgument("headless", default_value="false", description="Run Gazebo server headless (-s)"),
        DeclareLaunchArgument("launch_bridge", default_value="true", description="Launch ros_gz_bridge for farm topics"),
        DeclareLaunchArgument("launch_targets", default_value="false", description="Launch jasmine_farm_targets node"),
        DeclareLaunchArgument(
            "gz_partition",
            default_value="pluckatron_jasmine_farm",
            description="Isolated Gazebo transport partition to prevent attaching to other stale gz servers",
        ),
        OpaqueFunction(function=_launch_setup),
    ])
