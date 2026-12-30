"""Gazebo simulation + RViz mirror for web/--sim control.

Joint states come from Gazebo. joint_state_publisher_gui is intentionally
not started, so the web bridge owns the commanded pose.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    pkg_share = get_package_share_directory("d1_550_description")
    gazebo_launch = os.path.join(pkg_share, "launch", "gazebo.launch.py")

    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("rviz", default_value="true"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(gazebo_launch),
            launch_arguments={
                "gui": LaunchConfiguration("gui"),
                "rviz": LaunchConfiguration("rviz"),
            }.items(),
        ),
    ])
