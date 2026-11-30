# Copyright 2023 ArduPilot.org.
#
# This program is free software: you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation, either version 3 of the License, or
# (at your option) any later version.
#
# This program is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
# GNU General Public License for more details.
#
# You should have received a copy of the GNU General Public License
# along with this program. If not, see <https://www.gnu.org/licenses/>.

"""Launch an iris with a nadir camera and an Aion R1 rover in a custom world.

Both vehicles are spawned into the same Gazebo world (`my_world`) with separate
SITL instances (ports offset by 10*instance) and share a single global TF tree,
so one RViz instance can display both.
"""
import os
from pathlib import Path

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
    """Generate a launch description for the iris (nadir) + R1 rover."""
    pkg_project_bringup = get_package_share_directory("ardupilot_gz_bringup")
    pkg_project_gazebo = get_package_share_directory("ardupilot_gz_gazebo")
    pkg_ros_gz_sim = get_package_share_directory("ros_gz_sim")
    pkg_ardupilot_sitl = get_package_share_directory("ardupilot_sitl")
    pkg_ardupilot_gazebo = get_package_share_directory("ardupilot_gazebo")

    default_params = os.path.join(pkg_ardupilot_sitl, "config", "default_params")

    # Each vehicle must be given its own `defaults` explicitly: when two robot
    # launch files are included together they share a scope, so the last
    # declared `defaults` would otherwise leak into the other vehicle.
    iris_defaults = ",".join(
        [
            os.path.join(default_params, "copter.parm"),
            os.path.join(pkg_ardupilot_gazebo, "config", "gazebo-iris-gimbal.parm"),
            os.path.join(default_params, "dds_udp.parm"),
            os.path.join(default_params, "dds_use_ns.parm"),
        ]
    )
    rover_defaults = ",".join(
        [
            os.path.join(default_params, "rover.parm"),
            os.path.join(default_params, "rover-skid.parm"),
            os.path.join(pkg_ardupilot_gazebo, "config", "rover-externalnav.parm"),
            os.path.join(default_params, "dds_udp.parm"),
            os.path.join(default_params, "dds_use_ns.parm"),
        ]
    )

    # Iris with nadir camera (global namespace, instance 0).
    iris = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [
                PathJoinSubstitution(
                    [
                        pkg_project_bringup,
                        "launch",
                        "robots",
                        "iris_nadir.launch.py",
                    ]
                ),
            ]
        ),
        launch_arguments={
            "world_name": LaunchConfiguration("world_name"),
            "robot_name": "iris",
            "instance": "0",
            "sysid": "1",
            "x": "0.0",
            "y": "0.0",
            "z": "0.2",
            "Y": "0.0",
            "defaults": iris_defaults,
        }.items(),
        condition=IfCondition(LaunchConfiguration("spawn_iris")),
    )

    # Aion R1 rover (namespaced, instance 1, TF published globally).
    rover = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [
                PathJoinSubstitution(
                    [
                        pkg_project_bringup,
                        "launch",
                        "robots",
                        "r1_rover.launch.py",
                    ]
                ),
            ]
        ),
        launch_arguments={
            "namespace": "r1_rover",
            "world_name": LaunchConfiguration("world_name"),
            "robot_name": "r1_rover",
            "instance": "1",
            "sysid": "2",
            "x": "3.0",
            "y": "0.0",
            "z": "0.15",
            "Y": "1.5708",
            "tf_topic": "/tf",
            "tf_static_topic": "/tf_static",
            "frame_prefix": "r1_rover/",
            "use_dds_agent": "True",
            "defaults": rover_defaults,
        }.items(),
        condition=IfCondition(LaunchConfiguration("spawn_rover")),
    )

    # Gazebo.
    gz_sim_server = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            f'{Path(pkg_ros_gz_sim) / "launch" / "gz_sim.launch.py"}'
        ),
        launch_arguments={
            "gz_args": "-v4 -s -r "
            f'{Path(pkg_project_gazebo) / "worlds" / "my_world.sdf"}'
        }.items(),
        condition=IfCondition(LaunchConfiguration("use_gz_sim_server")),
    )

    gz_sim_gui = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            f'{Path(pkg_ros_gz_sim) / "launch" / "gz_sim.launch.py"}'
        ),
        launch_arguments={"gz_args": "-v4 -g"}.items(),
        condition=IfCondition(LaunchConfiguration("use_gz_sim_gui")),
    )

    # SLAM Toolbox on the rover lidar (prefixed frames keep it off the iris TF).
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [
                PathJoinSubstitution(
                    [
                        get_package_share_directory("slam_toolbox"),
                        "launch",
                        "online_async_launch.py",
                    ]
                ),
            ]
        ),
        launch_arguments={
            "slam_params_file": PathJoinSubstitution(
                [
                    pkg_project_bringup,
                    "config",
                    "slam_toolbox_r1_rover.yaml",
                ]
            ),
            "use_sim_time": "true",
        }.items(),
        condition=IfCondition(LaunchConfiguration("slam")),
    )

    # Bridge the iris odom tree into the SLAM map tree so one RViz fixed
    # frame can display both vehicles.
    map_to_odom = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        arguments=["0", "0", "0", "0", "0", "0", "map", "odom"],
        condition=IfCondition(LaunchConfiguration("slam")),
    )

    # RViz (single instance showing both vehicles).
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        namespace=LaunchConfiguration("namespace"),
        parameters=[{"use_sim_time": True}],
        arguments=[
            "-d",
            f'{Path(pkg_project_bringup) / "rviz" / "iris_nadir_r1_rover.rviz"}',
        ],
        condition=IfCondition(LaunchConfiguration("rviz")),
        remappings=[
            ("/tf", "tf"),
            ("/tf_static", "tf_static"),
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "namespace",
                default_value="",
                description="Robot namespace.",
            ),
            DeclareLaunchArgument(
                "world_name",
                default_value="my_world",
                description="Name of the Gazebo world (must match the SDF).",
            ),
            DeclareLaunchArgument(
                "use_gz_sim_server",
                default_value="true",
                description="Run the Gazebo server.",
            ),
            DeclareLaunchArgument(
                "use_gz_sim_gui",
                default_value="true",
                description="Run the Gazebo GUI.",
            ),
            DeclareLaunchArgument(
                "spawn_iris",
                default_value="true",
                description="Spawn the iris drone and start its SITL+ROS.",
            ),
            DeclareLaunchArgument(
                "spawn_rover",
                default_value="true",
                description="Spawn the R1 rover and start its SITL+ROS.",
            ),
            DeclareLaunchArgument(
                "rviz", default_value="true", description="Open RViz."
            ),
            DeclareLaunchArgument(
                "slam",
                default_value="true",
                description="Run SLAM Toolbox on the rover lidar.",
            ),
            gz_sim_server,
            gz_sim_gui,
            iris,
            rover,
            slam,
            map_to_odom,
            rviz,
        ]
    )
