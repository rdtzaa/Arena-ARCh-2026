"""Spawn Rover Steering v1 (differential drive) in the ARCh 2025 arena.

    ros2 launch rover_steering_v1 gazebo_arena.launch.py
    ros2 launch rover_steering_v1 gazebo_arena.launch.py gui:=false x:=5 y:=-8 yaw:=1.57

Drive it:
    ros2 run teleop_twist_keyboard teleop_twist_keyboard        # publishes /cmd_vel
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    rover_share = get_package_share_directory("rover_steering_v1")
    arena_share = get_package_share_directory("arch_arena")
    xacro_file = os.path.join(rover_share, "urdf", "rover_gazebo.urdf.xacro")

    robot_description = ParameterValue(
        Command(["xacro ", xacro_file,
                 " max_wheel_torque:=", LaunchConfiguration("max_wheel_torque"),
                 " wheel_mu_lateral:=", LaunchConfiguration("wheel_mu_lateral")]),
        value_type=str)

    # Default spawn: flat patch near the bottom gate, terrain z ~ -0.11 m.
    # z is the height of base_footprint (wheel contact); it drops a few cm on start.
    args = [
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("x", default_value="10.0"),
        DeclareLaunchArgument("y", default_value="-10.0"),
        DeclareLaunchArgument("z", default_value="0.0"),
        DeclareLaunchArgument("yaw", default_value="0.0"),
        DeclareLaunchArgument("max_wheel_torque", default_value="20.0",
                              description="Nm per wheel (joint effort limit)"),
        DeclareLaunchArgument("wheel_mu_lateral", default_value="0.5",
                              description="sideways tyre friction (longitudinal is 1.0)"),
    ]

    arena = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(arena_share, "launch", "arch_arena.launch.py")),
        launch_arguments={"gui": LaunchConfiguration("gui")}.items(),
    )

    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": robot_description, "use_sim_time": True}],
        output="screen",
    )

    spawn = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=["-topic", "robot_description", "-name", "rover",
                   "-x", LaunchConfiguration("x"), "-y", LaunchConfiguration("y"),
                   "-z", LaunchConfiguration("z"), "-Y", LaunchConfiguration("yaw")],
        output="screen",
    )

    # Gazebo <-> ROS topics of the rover ("]" = ROS to Gazebo, "[" = Gazebo to ROS);
    # /clock is bridged by the arena launch file
    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="rover_bridge",
        arguments=[
            "/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist",
            "/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry",
            "/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V",
            "/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model",
        ],
        parameters=[{"use_sim_time": True}],
        output="screen",
    )

    return LaunchDescription(args + [arena, robot_state_publisher, spawn, bridge])
