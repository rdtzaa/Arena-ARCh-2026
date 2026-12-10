"""ROS 2 Humble: start gazebo_ros with the ARCh 2025 arena.

    ros2 launch /path/to/gazebo/launch/arch_arena.launch.py            # with GUI
    ros2 launch /path/to/gazebo/launch/arch_arena.launch.py gui:=false # headless
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

HERE = os.path.dirname(os.path.realpath(__file__))
ROOT = os.path.dirname(HERE)


def generate_launch_description():
    gazebo_ros = get_package_share_directory("gazebo_ros")
    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true"),
        AppendEnvironmentVariable("GAZEBO_MODEL_PATH", os.path.join(ROOT, "models")),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(gazebo_ros, "launch", "gazebo.launch.py")),
            launch_arguments={
                "world": os.path.join(ROOT, "worlds", "arch_arena.world"),
                "gui": LaunchConfiguration("gui"),
                "verbose": "true",
            }.items(),
        ),
    ])
