"""Start Gazebo Harmonic (gz-sim 8) with the ARCh 2025 arena.

    ros2 launch arch_arena arch_arena.launch.py              # with GUI
    ros2 launch arch_arena arch_arena.launch.py gui:=false   # headless
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def flag(name, if_true, if_false=""):
    """Text that depends on a true/false launch argument."""
    return PythonExpression(
        ["'", if_true, "' if '", LaunchConfiguration(name), "'.lower() == 'true' else '", if_false, "'"])


def generate_launch_description():
    share = get_package_share_directory("arch_arena")
    ros_gz_sim = get_package_share_directory("ros_gz_sim")
    # model:// paths come from GZ_SIM_RESOURCE_PATH, set by hooks/arch_arena.dsv when the
    # workspace is sourced
    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true", description="Start the Gazebo window"),
        DeclareLaunchArgument("world", default_value=os.path.join(share, "worlds", "arch_arena.world")),
        DeclareLaunchArgument("verbose", default_value="false"),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(ros_gz_sim, "launch", "gz_sim.launch.py")),
            launch_arguments={
                # -r: start running; without GUI, cameras render through EGL (no display needed)
                "gz_args": ["-r '", LaunchConfiguration("world"), "'",
                            flag("gui", "", " -s --headless-rendering"),
                            flag("verbose", " -v 4")],
                "gz_version": "8",
                "on_exit_shutdown": "true",
            }.items(),
        ),
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            name="clock_bridge",
            arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"],
            output="screen",
        ),
    ])
