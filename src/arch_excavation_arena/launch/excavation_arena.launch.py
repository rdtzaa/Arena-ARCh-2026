"""Start Gazebo Harmonic with the Excavation & Autonomy arena and Rover Steering v1.

    ros2 launch arch_excavation_arena excavation_arena.launch.py                     # start in the RAZ
    ros2 launch arch_excavation_arena excavation_arena.launch.py layout:=start_bcz   # start on the BCZ side
    ros2 launch arch_excavation_arena excavation_arena.launch.py gui:=false camera_height:=0.6
    ros2 launch arch_excavation_arena excavation_arena.launch.py rover:=false        # arena only

The rover spawns in the middle of the start zone (worlds/<layout>.yaml) unless x, y or yaw is given.
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

ROVER_ARGS = ("max_wheel_torque", "wheel_mu_lateral", "camera_height", "camera_pitch")


def bridge(name, topics, **parameters):
    # "]" = ROS to Gazebo, "[" = Gazebo to ROS
    return Node(package="ros_gz_bridge", executable="parameter_bridge", name=name, arguments=topics,
                parameters=[{"use_sim_time": True, **parameters}], output="screen")


def setup(context):
    share = get_package_share_directory("arch_excavation_arena")
    ros_gz_sim = get_package_share_directory("ros_gz_sim")
    value = lambda name: LaunchConfiguration(name).perform(context)
    true = lambda name: value(name).lower() == "true"

    # model:// paths come from GZ_SIM_RESOURCE_PATH, set by hooks/arch_excavation_arena.dsv when
    # the workspace is sourced
    world = os.path.join(share, "worlds", value("layout") + ".world")
    if not os.path.isfile(world):
        raise RuntimeError("no such layout: %s" % world)
    actions = [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(ros_gz_sim, "launch", "gz_sim.launch.py")),
            launch_arguments={
                # -r: start running; without GUI, cameras render through EGL (no display needed)
                "gz_args": "-r '%s'%s%s" % (world, "" if true("gui") else " -s --headless-rendering",
                                            " -v 4" if true("verbose") else ""),
                "gz_version": "8",
                "on_exit_shutdown": "true",
            }.items()),
        bridge("arena_bridge", [
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
            # silent until something touches a wall, rock or stick
            "/arena/contacts@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts"]),
    ]
    if not true("rover"):
        return actions

    spawn = yaml.safe_load(open(os.path.join(share, "worlds", value("layout") + ".yaml")))["start"]["spawn"]
    x, y, yaw = (value(k) or str(spawn[k]) for k in ("x", "y", "yaw"))
    xacro = ["xacro ", os.path.join(share, "urdf", "rover_with_camera.urdf.xacro")]
    for name in ROVER_ARGS:
        xacro += [" %s:=" % name, LaunchConfiguration(name)]
    return actions + [
        Node(package="robot_state_publisher", executable="robot_state_publisher", output="screen",
             parameters=[{"robot_description": ParameterValue(Command(xacro), value_type=str),
                          "use_sim_time": True}]),
        Node(package="ros_gz_sim", executable="create", output="screen",
             arguments=["-topic", "robot_description", "-name", "rover",
                        "-x", x, "-y", y, "-z", value("z"), "-Y", yaw]),
        # same topics as rover_steering_v1/launch/gazebo_arena.launch.py
        bridge("rover_bridge", [
            "/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist",
            "/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry",
            "/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V",
            "/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model"]),
        # lazy: Gazebo renders the camera only while a ROS node subscribes to it
        bridge("camera_bridge", [
            "/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image",
            "/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo"], lazy=True),
    ]


def generate_launch_description():
    arg = DeclareLaunchArgument
    return LaunchDescription([
        arg("layout", default_value="start_raz", description="start_raz or start_bcz"),
        arg("gui", default_value="true", description="Start the Gazebo window"),
        arg("rover", default_value="true", description="Spawn Rover Steering v1 with a front camera"),
        arg("verbose", default_value="false"),
        arg("x", default_value="", description="Spawn pose; empty = middle of the start zone"),
        arg("y", default_value=""),
        arg("yaw", default_value=""),
        arg("z", default_value="0.03", description="Height of the wheel contact above z = 0; it drops on start"),
        arg("max_wheel_torque", default_value="20.0", description="Nm per wheel (joint effort limit)"),
        arg("wheel_mu_lateral", default_value="0.5", description="sideways tyre friction (longitudinal is 1.0)"),
        arg("camera_height", default_value="0.5", description="Lens above the ground (m); assumption"),
        arg("camera_pitch", default_value="0.0", description="rad, positive looks down; assumption"),
        OpaqueFunction(function=setup),
    ])
