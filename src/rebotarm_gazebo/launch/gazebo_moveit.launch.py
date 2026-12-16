from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("headless", default_value="false"),
            DeclareLaunchArgument("use_rviz", default_value="true"),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [FindPackageShare("rebotarm_gazebo"), "launch", "gazebo.launch.py"]
                    )
                ),
                launch_arguments={
                    "headless": LaunchConfiguration("headless"),
                    "use_moveit": "true",
                    "use_rviz": LaunchConfiguration("use_rviz"),
                }.items(),
            ),
        ]
    )
