import os
from importlib.machinery import SourceFileLoader

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "world",
                default_value=PathJoinSubstitution(
                    [FindPackageShare("rebotarm_gazebo"), "worlds", "empty_rebot.sdf"]
                ),
                description="Path to the Gazebo SDF world file",
            ),
            DeclareLaunchArgument(
                "headless",
                default_value="false",
                description="Run Gazebo Sim without GUI (-s)",
            ),
            DeclareLaunchArgument(
                "use_moveit",
                default_value="false",
                description="Also launch MoveIt 2 move_group and RViz2",
            ),
            DeclareLaunchArgument(
                "use_rviz",
                default_value="true",
                description="Launch RViz2 when use_moveit is true",
            ),
            OpaqueFunction(function=_launch_setup),
        ]
    )


def _launch_setup(context, *args, **kwargs):
    del args, kwargs

    pkg_gazebo = get_package_share_directory("rebotarm_gazebo")
    pkg_bringup = get_package_share_directory("rebotarm_bringup")
    pkg_ros_gz_sim = get_package_share_directory("ros_gz_sim")

    world = LaunchConfiguration("world").perform(context)
    headless = LaunchConfiguration("headless").perform(context).strip().lower() == "true"
    use_moveit = LaunchConfiguration("use_moveit").perform(context).strip().lower() == "true"

    # Allow Gazebo Sim to resolve package://rebotarm_bringup/... mesh URIs
    gz_resource_path = AppendEnvironmentVariable(
        name="GZ_SIM_RESOURCE_PATH",
        value=os.path.dirname(pkg_bringup),
    )

    xacro_file = os.path.join(pkg_gazebo, "description", "rebotarm_rs_gazebo.urdf.xacro")
    controllers_file = os.path.join(pkg_gazebo, "config", "gz_ros2_controllers.yaml")
    initial_positions_file = os.path.join(pkg_gazebo, "config", "initial_positions_gz.yaml")
    robot_description_content = ParameterValue(
        Command(
            [
                FindExecutable(name="xacro"),
                " ",
                xacro_file,
                " controllers_file:=",
                controllers_file,
                " initial_positions_file:=",
                initial_positions_file,
            ]
        ),
        value_type=str,
    )
    robot_description = {"robot_description": robot_description_content}

    gz_args = f"-r -s {world}" if headless else f"-r {world}"
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, "launch", "gz_sim.launch.py")
        ),
        launch_arguments={"gz_args": gz_args}.items(),
    )

    clock_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"],
        output="screen",
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="both",
        parameters=[robot_description, {"use_sim_time": True}],
    )

    spawn_robot = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=[
            "-topic",
            "robot_description",
            "-name",
            "rebot_arm_rs",
            "-allow_renaming",
            "true",
        ],
        output="screen",
    )

    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "--controller-manager",
            "/controller_manager",
        ],
        output="screen",
    )

    rebotarm_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "rebotarm_controller",
            "--controller-manager",
            "/controller_manager",
        ],
        output="screen",
    )

    gripper_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "gripper_controller",
            "--controller-manager",
            "/controller_manager",
        ],
        output="screen",
    )

    spawn_jsb_after_robot = RegisterEventHandler(
        OnProcessExit(
            target_action=spawn_robot,
            on_exit=[joint_state_broadcaster_spawner],
        )
    )

    spawn_controllers_after_jsb = RegisterEventHandler(
        OnProcessExit(
            target_action=joint_state_broadcaster_spawner,
            on_exit=[rebotarm_controller_spawner, gripper_controller_spawner],
        )
    )

    actions = [
        gz_resource_path,
        gz_sim,
        clock_bridge,
        robot_state_publisher,
        spawn_robot,
        spawn_jsb_after_robot,
        spawn_controllers_after_jsb,
    ]

    if use_moveit:
        from moveit_configs_utils import MoveItConfigsBuilder

        pkg_moveit = get_package_share_directory("rebotarm_moveit_config")
        moveit_launch_common = SourceFileLoader(
            "moveit_launch_common",
            os.path.join(pkg_moveit, "launch", "moveit_launch_common.py"),
        ).load_module()

        moveit_config = (
            MoveItConfigsBuilder("rebotarm", package_name="rebotarm_moveit_config")
            .robot_description(file_path=xacro_file)
            .robot_description_semantic(file_path="config/rebotarm_rs.srdf")
            .robot_description_kinematics(file_path="config/kinematics.yaml")
            .joint_limits(file_path="config/joint_limits_rs.yaml")
            .trajectory_execution(file_path="config/moveit_controllers_rs.yaml")
            .planning_scene_monitor(
                publish_robot_description=True,
                publish_robot_description_semantic=True,
            )
            .planning_pipelines(pipelines=["ompl"])
            .to_moveit_configs()
        )
        moveit_config = moveit_launch_common.apply_rviz_urdf_compat(moveit_config)
        moveit_params = moveit_launch_common.moveit_parameters(moveit_config)
        moveit_params["use_sim_time"] = True

        move_group_node = Node(
            package="moveit_ros_move_group",
            executable="move_group",
            output="screen",
            parameters=[moveit_params],
        )

        rviz_config = PathJoinSubstitution(
            [FindPackageShare("rebotarm_gazebo"), "rviz", "moveit_gazebo.rviz"]
        )
        rviz_node = Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            output="screen",
            arguments=["-d", rviz_config],
            condition=IfCondition(LaunchConfiguration("use_rviz")),
            parameters=[moveit_params],
        )

        start_moveit_after_controllers = RegisterEventHandler(
            OnProcessExit(
                target_action=rebotarm_controller_spawner,
                on_exit=[move_group_node, rviz_node],
            )
        )
        actions.append(start_moveit_after_controllers)

    return actions
