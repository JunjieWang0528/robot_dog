import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("d1_550_description")
    urdf_path = os.path.join(pkg_share, "urdf", "d1_550_description.urdf")
    rviz_path = os.path.join(pkg_share, "config", "display.rviz")
    gazebo_ros_share = get_package_share_directory("gazebo_ros")

    model_path = os.path.dirname(pkg_share)
    existing = os.environ.get("GAZEBO_MODEL_PATH", "")
    gazebo_model_path = model_path if not existing else model_path + os.pathsep + existing

    with open(urdf_path, "r", encoding="utf-8") as urdf_file:
        robot_description = urdf_file.read()

    gui = LaunchConfiguration("gui")
    rviz = LaunchConfiguration("rviz")

    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true",
                              description="Start gzclient. Set false for headless gzserver."),
        DeclareLaunchArgument("rviz", default_value="false",
                              description="Also start RViz mirroring /joint_states."),
        SetEnvironmentVariable("GAZEBO_MODEL_PATH", gazebo_model_path),
        # Offline VM: skip models.gazebosim.org or gzserver can stall before factory advertises /spawn_entity.
        SetEnvironmentVariable("GAZEBO_MODEL_DATABASE_URI", ""),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(gazebo_ros_share, "launch", "gazebo.launch.py")
            ),
            launch_arguments={"gui": gui}.items(),
        ),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            output="screen",
            parameters=[{"robot_description": robot_description, "use_sim_time": True}],
        ),
        # Joint states come from the Gazebo plugin. Do not start
        # joint_state_publisher(_gui); it would fight the commanded pose.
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
            period=3.0,
            actions=[
                Node(
                    package="gazebo_ros",
                    executable="spawn_entity.py",
                    name="spawn_d1_550",
                    output="screen",
                    arguments=[
                        "-entity", "d1_550",
                        "-topic", "robot_description",
                        "-x", "0",
                        "-y", "0",
                        "-z", "0",
                        "-unpause",
                        "-timeout", "60",
                    ],
                )
            ],
        ),
    ])
