"""Run the autonomous phase of the Excavation & Autonomy Task in Gazebo with one command.

    ros2 launch arch_task4_autonomy task4.launch.py                                  # start_raz, Mid-360
    ros2 launch arch_task4_autonomy task4.launch.py layout:=start_bcz lidar:=vlp16
    ros2 launch arch_task4_autonomy task4.launch.py gui:=false rviz:=false exit_when_done:=true

Frames: map -> odom -> camera_init -> body -> base_footprint -> rover links. FAST-LIO publishes
camera_init -> body. camera_init is where the IMU was at the start, which is known from the start pose
in the map given to the teams and the mounting of the LiDAR.
"""
import math
import os
import tempfile

import numpy as np
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler,
                            SetEnvironmentVariable, Shutdown)
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

PKG = "arch_task4_autonomy"
TOPICS = {"mid360": ("/livox/lidar", "/livox/imu"), "vlp16": ("/velodyne_points", "/imu/data")}


def python_node(executable, **kw):
    """A node of this package with sim time from the 100 Hz clock, see src/clock_throttle.cpp."""
    kw["parameters"] = [{"use_sim_time": True}] + kw.get("parameters", [])
    return Node(package=PKG, executable=executable, output="screen", remappings=[("/clock", "/clock_100hz")], **kw)


def pose(x=0.0, y=0.0, z=0.0, pitch=0.0, yaw=0.0):
    cp, sp, cy, sy = math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
    T = np.eye(4)
    T[:3, :3] = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]]) @ np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    T[:3, 3] = x, y, z
    return T


def static_tf(T, parent, child):
    pitch, yaw, roll = -math.asin(T[2, 0]), math.atan2(T[1, 0], T[0, 0]), math.atan2(T[2, 1], T[2, 2])
    values = zip(("--x", "--y", "--z", "--roll", "--pitch", "--yaw"), (*T[:3, 3], roll, pitch, yaw))
    return Node(package="tf2_ros", executable="static_transform_publisher", name="tf_%s_%s" % (parent, child),
                arguments=[str(a) for kv in values for a in (kv[0], "%.9f" % kv[1])] +
                          ["--frame-id", parent, "--child-frame-id", child],
                parameters=[{"use_sim_time": True}])


def setup(context):
    share, arena_share = get_package_share_directory(PKG), get_package_share_directory("arch_excavation_arena")
    value = lambda name: LaunchConfiguration(name).perform(context)
    true = lambda name: value(name).lower() == "true"
    sim_time = {"use_sim_time": True}
    layout, lidar = value("layout"), value("lidar")
    if lidar not in TOPICS:
        raise RuntimeError("lidar must be one of: " + ", ".join(TOPICS))

    # ---- arena. arena_dir: folder written by generate_arena.py --out, for other rock positions
    arena_dir = value("arena_dir") or arena_share
    arena_file = os.path.join(arena_dir, "worlds", layout + ".yaml")
    arena = yaml.safe_load(open(arena_file))
    if value("arena_dir"):
        world = os.path.join(arena_dir, "worlds", layout + ".world")
        actions = [
            SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH", os.path.join(arena_dir, "models") + ":" +
                                   os.environ.get("GZ_SIM_RESOURCE_PATH", "")),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(get_package_share_directory("ros_gz_sim"),
                                                           "launch", "gz_sim.launch.py")),
                launch_arguments={"gz_args": "-r '%s'%s" % (world, "" if true("gui") else " -s --headless-rendering"),
                                  "gz_version": "8", "on_exit_shutdown": "true"}.items()),
            Node(package="ros_gz_bridge", executable="parameter_bridge", name="arena_bridge", parameters=[sim_time],
                 arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
                            "/arena/contacts@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts"])]
    else:
        actions = [IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(arena_share, "launch", "excavation_arena.launch.py")),
            launch_arguments={"layout": layout, "gui": value("gui"), "rover": "false"}.items())]

    # the stack only gets what the teams are told: no rocks, no craters
    public = tempfile.NamedTemporaryFile("w", prefix="task4_map_", suffix=".yaml", delete=False)
    yaml.safe_dump({k: arena[k] for k in ("layout", "arena", "start", "zones", "tags")}, public)
    public.close()
    actions.append(RegisterEventHandler(OnShutdown(on_shutdown=lambda *_: os.path.exists(public.name) and
                                                   os.remove(public.name) or None)))

    # ---- rover with LiDAR and IMU
    sensors = yaml.safe_load(open(os.path.join(share, "config", "sensors.yaml")))
    spec = sensors[lidar]
    mount = {k: float(value(a) or spec["mount"][k]) for k, a in
             (("x", "lidar_x"), ("z", "lidar_height"), ("pitch", "lidar_pitch"))}
    fast_lio = os.path.join(share, "config", "fast_lio_%s.yaml" % lidar)
    ext = yaml.safe_load(open(fast_lio))["/**"]["ros__parameters"]["mapping"]["extrinsic_T"]
    xacro_args = dict(lidar=lidar, lidar_x=mount["x"], lidar_z=mount["z"], lidar_pitch=mount["pitch"],
                      ext_x=ext[0], ext_y=ext[1], ext_z=ext[2], **sensors["imu"],
                      **{k: v for k, v in spec.items() if k != "mount"})
    xacro = "xacro '%s' " % os.path.join(share, "urdf", "rover_autonomy.urdf.xacro") + \
            " ".join("%s:=%s" % kv for kv in xacro_args.items())
    spawn = arena["start"]["spawn"]
    actions += [
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[sim_time, {"robot_description": ParameterValue(Command([xacro]), value_type=str)}]),
        Node(package="ros_gz_sim", executable="create",
             arguments=["-topic", "robot_description", "-name", "rover", "-x", str(spawn["x"]), "-y", str(spawn["y"]),
                        "-z", "0.03", "-Y", str(spawn["yaw"])]),
        Node(package="ros_gz_bridge", executable="parameter_bridge", name="rover_bridge", parameters=[sim_time],
             arguments=["/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist",
                        "/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model",
                        "/lidar/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked",
                        "/imu@sensor_msgs/msg/Imu[gz.msgs.IMU"],
             remappings=[("/lidar/points", "/sim/lidar/points"), ("/imu", "/sim/imu")]),
        # ground truth, for the referee only
        Node(package="ros_gz_bridge", executable="parameter_bridge", name="ground_truth_bridge", parameters=[sim_time],
             arguments=["/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry"],
             remappings=[("/odom", "/ground_truth/odom")]),
    ]

    actions.append(Node(package=PKG, executable="clock_throttle"))

    # ---- localisation
    base_to_imu = pose(x=mount["x"], z=mount["z"], pitch=mount["pitch"]) @ pose(*(-v for v in ext))
    start = pose(x=spawn["x"], y=spawn["y"], yaw=spawn["yaw"])
    actions += [
        Node(package=PKG, executable="sensor_adapter", output="screen",
             parameters=[sim_time, {"lidar": lidar, "cloud_out": TOPICS[lidar][0], "imu_out": TOPICS[lidar][1]}]),
        Node(package="fast_lio", executable="fastlio_mapping", output="log", parameters=[fast_lio, sim_time]),
        static_tf(np.eye(4), "map", "odom"),
        static_tf(start @ base_to_imu, "odom", "camera_init"),
        static_tf(np.linalg.inv(base_to_imu), "body", "base_footprint"),
    ]

    # ---- navigation and mission
    if true("autonomy"):
        nav = os.path.join(share, "config", "nav2_params.yaml")
        servers = {"controller_server": "nav2_controller", "planner_server": "nav2_planner",
                   "behavior_server": "nav2_behaviors", "bt_navigator": "nav2_bt_navigator"}
        for name, package in servers.items():
            params = [nav, sim_time]
            if name == "bt_navigator":
                tree = os.path.join(share, "behavior_trees", "navigate.xml")
                params.append({"default_nav_to_pose_bt_xml": tree, "default_nav_through_poses_bt_xml": tree})
            actions.append(Node(package=package, executable=name, name=name, output="screen", parameters=params))
        actions += [
            Node(package=PKG, executable="nav2_startup.py", output="screen", parameters=[{"node_names": list(servers)}]),
            python_node("odom_twist_node.py"),
            python_node("obstacle_map_node.py", parameters=[{"arena_map": public.name}]),
            python_node("excavator_placeholder.py"),
            python_node("mission_node.py", parameters=[{"arena_map": public.name}]),
        ]
    if true("rviz"):
        actions.append(Node(package="rviz2", executable="rviz2", parameters=[sim_time],
                            arguments=["-d", os.path.join(share, "rviz", "task4.rviz")]))
    if true("referee"):
        referee = python_node("referee_node.py", sigterm_timeout="20", parameters=[
            {"arena_file": arena_file, "result_file": value("result_file"), "label": "%s %s" % (layout, lidar)}])
        actions.append(referee)
        if true("exit_when_done"):
            actions.append(RegisterEventHandler(OnProcessExit(target_action=referee, on_exit=[Shutdown()])))
    return actions


def generate_launch_description():
    def arg(name, default, description):
        return DeclareLaunchArgument(name, default_value=default, description=description)
    return LaunchDescription([
        arg("layout", "start_raz", "start_raz or start_bcz"),
        arg("lidar", "mid360", "mid360 or vlp16"),
        arg("lidar_x", "", "LiDAR ahead of the rover centre (m); empty = config/sensors.yaml. Assumption"),
        arg("lidar_height", "", "LiDAR above the ground (m). Assumption"),
        arg("lidar_pitch", "", "rad, positive looks down. Assumption"),
        arg("gui", "true", "Start the Gazebo window"),
        arg("rviz", "true", "Start RViz"),
        arg("autonomy", "true", "Start Nav2 and the mission"),
        arg("referee", "true", "Judge the run from ground truth"),
        arg("result_file", "", "The referee writes its verdict here as JSON"),
        arg("exit_when_done", "false", "Stop everything after the verdict"),
        arg("arena_dir", "", "Folder with models/ and worlds/ from generate_arena.py --out; empty = installed arena"),
        OpaqueFunction(function=setup),
    ])
