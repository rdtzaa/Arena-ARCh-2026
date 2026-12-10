#!/usr/bin/env python3

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch.substitutions import Command


def generate_launch_description():
    
    # Get the package directory
    pkg_share = get_package_share_directory('rover_steering_v1')
    
    # Path to the URDF file
    urdf_file = os.path.join(pkg_share, 'urdf', 'Rover Steering v1.urdf')
    
    # Robot description parameter
    with open(urdf_file, 'r') as infp:
        robot_desc = infp.read()
    
    # Robot state publisher node
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        parameters=[{'robot_description': robot_desc}],
        output='screen'
    )
    
    # # Joint state publisher GUI node
    # joint_state_publisher_gui_node = Node(
    #     package='joint_state_publisher_gui',
    #     executable='joint_state_publisher_gui',
    #     name='joint_state_publisher_gui',
    #     output='screen'
    # )
    
    # RViz2 node
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', os.path.join(pkg_share, 'config', 'display.rviz')],
        output='screen'
    )
    
    return LaunchDescription([
        robot_state_publisher_node,
        # joint_state_publisher_gui_node,
        rviz_node,
    ])
