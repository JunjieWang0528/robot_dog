"""Spawn the combined Go2+D1 model in the pick-place world."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup_share = get_package_share_directory("go2_d1_bringup")
    d1_share = get_package_share_directory("d1_550_description")
    go2_share = get_package_share_directory("go2_description")
    gazebo_ros_share = get_package_share_directory("gazebo_ros")

    urdf_path = os.path.join(bringup_share, "urdf", "go2_d1.urdf")
    world_path = os.path.join(bringup_share, "worlds", "pick_place.world")
    rviz_path = os.path.join(bringup_share, "config", "display.rviz")

    model_paths = [
        os.path.dirname(d1_share),
        os.path.dirname(go2_share),
        os.path.dirname(bringup_share),
        os.path.join(bringup_share, "models"),
    ]
    existing = os.environ.get("GAZEBO_MODEL_PATH", "")
    gazebo_model_path = os.pathsep.join([p for p in model_paths if p] + ([existing] if existing else []))
    plugin_dir = os.path.join(get_package_share_directory("go2_d1_bringup"), "..", "..", "lib")
    plugin_dir = os.path.abspath(plugin_dir)
    existing_plugins = os.environ.get("GAZEBO_PLUGIN_PATH", "")
    gazebo_plugin_path = os.pathsep.join([plugin_dir] + ([existing_plugins] if existing_plugins else []))

    with open(urdf_path, "r", encoding="utf-8") as urdf_file:
        robot_description = urdf_file.read()

    gui = LaunchConfiguration("gui")
    rviz = LaunchConfiguration("rviz")
    spawn_z = LaunchConfiguration("spawn_z")
    spawn_x = LaunchConfiguration("spawn_x")
    spawn_y = LaunchConfiguration("spawn_y")

    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("rviz", default_value="false"),
        DeclareLaunchArgument("spawn_z", default_value="0.40"),
        DeclareLaunchArgument("spawn_x", default_value="-0.55"),
        DeclareLaunchArgument("spawn_y", default_value="0.0"),
        SetEnvironmentVariable("GAZEBO_MODEL_PATH", gazebo_model_path),
        SetEnvironmentVariable("GAZEBO_PLUGIN_PATH", gazebo_plugin_path),
        SetEnvironmentVariable("GAZEBO_MODEL_DATABASE_URI", ""),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(gazebo_ros_share, "launch", "gzserver.launch.py")
            ),
            launch_arguments={"world": world_path}.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(gazebo_ros_share, "launch", "gzclient.launch.py")
            ),
            condition=IfCondition(gui),
        ),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            output="screen",
            parameters=[{
                "robot_description": robot_description,
                "use_sim_time": True,
            }],
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            output="screen",
            arguments=["-d", rviz_path],
            parameters=[{"use_sim_time": True}],
            condition=IfCondition(rviz),
        ),
        TimerAction(
            period=6.0,
            actions=[
                Node(
                    package="gazebo_ros",
                    executable="spawn_entity.py",
                    name="spawn_go2_d1",
                    output="screen",
                    arguments=[
                        "-entity", "go2_d1",
                        "-topic", "robot_description",
                        "-x", spawn_x,
                        "-y", spawn_y,
                        "-z", spawn_z,
                        "-timeout", "90",
                    ],
                )
            ],
        ),
    ])
