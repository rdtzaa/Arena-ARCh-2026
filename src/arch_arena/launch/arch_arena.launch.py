"""Start Gazebo Classic (gazebo_ros) with the ARCh 2025 arena.

    ros2 launch arch_arena arch_arena.launch.py              # with GUI
    ros2 launch arch_arena arch_arena.launch.py gui:=false   # headless
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    share = get_package_share_directory("arch_arena")
    gazebo_ros = get_package_share_directory("gazebo_ros")
    # model paths come from the <gazebo_ros gazebo_model_path=.../> export in package.xml
    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true", description="Start gzclient"),
        DeclareLaunchArgument("world", default_value=os.path.join(share, "worlds", "arch_arena.world")),
        DeclareLaunchArgument("verbose", default_value="false"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(gazebo_ros, "launch", "gazebo.launch.py")),
            launch_arguments={
                "world": LaunchConfiguration("world"),
                "gui": LaunchConfiguration("gui"),
                "verbose": LaunchConfiguration("verbose"),
            }.items(),
        ),
    ])
