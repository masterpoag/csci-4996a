"""Launch a wildthumper rover in the playpen world with SLAM Toolbox."""
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch.substitutions import PathJoinSubstitution

from launch_ros.actions import Node


def generate_launch_description():
    """Generate a launch description for SLAM with the wildthumper rover."""
    pkg_bringup = get_package_share_directory("ardupilot_gz_bringup")
    pkg_slam_toolbox = get_package_share_directory("slam_toolbox")

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [
                PathJoinSubstitution(
                    [pkg_bringup, "launch", "wildthumper_playpen.launch.py"]
                ),
            ]
        ),
        launch_arguments={
            "rviz": "false",
            "use_gz_sim_gui": LaunchConfiguration("use_gz_sim_gui"),
        }.items(),
    )

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [
                PathJoinSubstitution(
                    [pkg_slam_toolbox, "launch", "online_async_launch.py"]
                ),
            ]
        ),
        launch_arguments={
            "slam_params_file": PathJoinSubstitution(
                [pkg_bringup, "config", "slam_toolbox_wildthumper.yaml"]
            ),
            "use_sim_time": "true",
        }.items(),
    )

    rviz = Node(
        package="rviz2",
        executable="rviz2",
        parameters=[{"use_sim_time": True}],
        arguments=[
            "-d",
            PathJoinSubstitution(
                [pkg_slam_toolbox, "config", "slam_toolbox_default.rviz"]
            ),
        ],
        condition=IfCondition(LaunchConfiguration("rviz")),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "use_gz_sim_gui",
                default_value="true",
                description="Run the Gazebo GUI.",
            ),
            DeclareLaunchArgument(
                "rviz",
                default_value="true",
                description="Open RViz with the SLAM Toolbox config.",
            ),
            sim,
            slam,
            rviz,
        ]
    )
